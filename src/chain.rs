//! A part run live from its measured frames ([`crate::fine`]): neighbors are joined by the
//! stiffness the straight part was measured to have, all of them are solved together, and the
//! mesh follows with its walls.
#![allow(clippy::needless_range_loop)] // the sums read as they are written on paper
use crate::fine::*;
use crate::math::{Quat, V3};
use crate::Rigid;

type M3 = [[f64; 3]; 3];
/// A turn, x y z w.
type Q = [f64; 4];

fn times(a: Q, b: Q) -> Q {
    let (u, v) = ([a[0], a[1], a[2]], [b[0], b[1], b[2]]);
    let c = add(add(mul(v, a[3]), mul(u, b[3])), cross(u, v));
    [c[0], c[1], c[2], a[3] * b[3] - dot(u, v)]
}
fn unit(a: Q) -> Q { let l = 1.0 / a.iter().map(|x| x * x).sum::<f64>().sqrt().max(1e-300); a.map(|x| x * l) }
fn back(a: Q) -> Q { [-a[0], -a[1], -a[2], a[3]] }
// Turns are small, in a step and from one slice to the next: their sines and arcs are worked out by as many
// of their first terms as a number has places for, several times as fast.
fn turn(v: P3) -> Q {
    let b = dot(v, v) / 4.0;
    let (s, c) = if b < 1e-2 {
        (1.0 - b / 6.0 * (1.0 - b / 20.0 * (1.0 - b / 42.0 * (1.0 - b / 72.0 * (1.0 - b / 110.0)))), 1.0 - b / 2.0 * (1.0 - b / 12.0 * (1.0 - b / 30.0 * (1.0 - b / 56.0 * (1.0 - b / 90.0 * (1.0 - b / 132.0))))))
    } else { let a = b.sqrt(); (a.sin() / a, a.cos()) };
    let s = 0.5 * s;
    [v[0] * s, v[1] * s, v[2] * s, c]
}
/// The turn as its axis times its angle, the short way round.
fn angle(q: Q) -> P3 {
    let q = if q[3] < 0.0 { q.map(|x| -x) } else { q };
    let b = dot([q[0], q[1], q[2]], [q[0], q[1], q[2]]);
    let arc = if b < 2.5e-2 {
        1.0 + b / 6.0 * (1.0 + b * (9.0 / 20.0) * (1.0 + b * (25.0 / 42.0) * (1.0 + b * (49.0 / 72.0) * (1.0 + b * (81.0 / 110.0) * (1.0 + b * (121.0 / 156.0) * (1.0 + b * (169.0 / 210.0) * (1.0 + b * (225.0 / 272.0))))))))
    } else { let s = b.sqrt(); s.atan2(q[3]) / s };
    mul([q[0], q[1], q[2]], 2.0 * arc)
}
fn half(a: Q, b: Q) -> Q { let s = if (0..4).map(|i| a[i] * b[i]).sum::<f64>() < 0.0 { -1.0 } else { 1.0 }; unit(std::array::from_fn(|i| a[i] + s * b[i])) }
fn rows(q: Q) -> M3 {
    let [x, y, z, w] = q;
    [[1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)], [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)], [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)]]
}
fn on(m: &M3, v: P3) -> P3 { [dot(m[0], v), dot(m[1], v), dot(m[2], v)] }
fn off(m: &M3, v: P3) -> P3 { std::array::from_fn(|i| m[0][i] * v[0] + m[1][i] * v[1] + m[2][i] * v[2]) }
fn p3(v: V3) -> P3 { [v.x as f64, v.y as f64, v.z as f64] }
fn v3f(p: P3) -> V3 { crate::v3(p[0] as f32, p[1] as f32, p[2] as f32) }
fn quat(q: Quat) -> Q { [q.v.x as f64, q.v.y as f64, q.v.z as f64, q.w as f64] }

/// A hand pulls a vertex to a point: a spring, N/m, that never pulls harder than when the point is `far` away, m.
#[derive(Clone, Copy, PartialEq)]
pub(crate) struct Hand { pub vert: usize, pub to: V3, pub strength: f64, pub far: f64 }

/// The frames that are held stay where they are, whatever the others do.
fn fasten<const N: usize>(held: &[bool], diag: &mut [M6], low: &mut [M6], rhs: &mut [[[f64; N]; 6]]) {
    let n = held.len();
    for i in 0..n { if held[i] {
        diag[i] = std::array::from_fn(|a| std::array::from_fn(|b| if a == b { 1.0 } else { 0.0 }));
        rhs[i] = [[0.0; N]; 6];
        low[i] = [[0.0; 6]; 6];
        if i + 1 < n { low[i + 1] = [[0.0; 6]; 6]; }
    } }
}

/// A live part. Positions and turns are those of its frames; a turn is counted from the part as
/// it was modeled.
pub struct Chain {
    made: Measured,
    x: Each<P3>, q: Each<Q>, v: Each<P3>, spin: Each<P3>,
    /// What each held end is fixed to, and where on it.
    ends: [Option<(usize, P3, Q)>; 2],
    /// Each joint's strain and load in its own axes, after the last step.
    strain: Each<[f64; 6]>, load: Each<[f64; 6]>,
    /// Seconds by which a joint's force runs ahead of its stretch: the material's own loss.
    pub loss: f64,
    /// The step before the last: how far everything went in it, its speeds and strains, and its
    /// length; nothing after a knock.
    before: Option<Before>,
    /// What may touch in the next few steps: each slice beside each part, slice after slice, and
    /// last its own walls that face each other.
    beside: Vec<Beside>,
    /// What it did to the frame at either end in the last step, with that frame's own weight and swing.
    bore: [[f64; 6]; 2],
    /// What the pushes of the last step did to each frame: the next step's will be much the same.
    push: Each<[f64; 6]>,
    /// Whether its own walls pressed on each other in the last step: they rub, which calms it.
    rubs: bool,
    /// How deep its walls have been in each other lately, in walls.
    deep: f64,
    /// The step to come as [`Chain::lean`] has it, and the place its equations are worked out in.
    ready: Option<Box<Ready>>,
    /// How deep each point that feels parts sat in the part at either end when it was modeled.
    sat: [Vec<f64>; 2],
    /// The part each end is joined to: the last slice there does not feel it, as a hook sits on its
    /// pin and a collar on its rim.
    pub joined: [Option<usize>; 2],
    /// The points that feel parts; each slice's, in patches of neighbors; how far a slice's points
    /// are from its middle, and the farthest of all.
    felt: Vec<Vert>, slices: Vec<(Vec<Patch>, f64)>, wide: f64,
}
/// Two walls, or a wall and a part, about to touch: the room between them now and after the step,
/// which walls they are, and how each frame's move changes that room.
struct Close { gap: f64, after: f64, group: [u32; 3], rows: Rows, on: Option<Touch> }
/// How moves of some frames change one length, and how far something goes along with one joint.
type Rows = Each<(usize, [f64; 6]), 4>;
type Answer = (usize, [[f64; 6]; 2]);
/// How pushes move each frame, what they do to each, whether there are any, and how deep its own
/// walls are in each other.
type Pushed = (Each<[f64; 6]>, Each<[f64; 6]>, bool, Option<f64>);
/// Where a point of the skin touches a part, for friction: the point, the part, and the way out of it.
#[derive(Clone, Copy)]
struct Touch { point: u32, part: usize, at: P3, way: P3 }
/// The most pushes solved together.
const MOST: usize = 36;
/// The pushes that leave no overlap, given how much `left` each has without any and what each does
/// to every other: solved together, those that would pull let go, those that still overlap added,
/// until neither is left.
fn pushes(w: &[[f64; MOST]; MOST], left: &[f64], on: &mut [bool; MOST], least: f64) -> [f64; MOST] {
    let m = left.len();
    let mut push = [0.0; MOST];
    for _ in 0..12 {
        let some: Vec<usize> = (0..m).filter(|c| on[*c]).collect();
        let mut l = [[0.0; MOST]; MOST];
        let mut y = [0.0; MOST];
        for (i, &a) in some.iter().enumerate() {
            for (j, &b) in some[..=i].iter().enumerate() {
                let s = w[a][b] - (0..j).map(|q| l[i][q] * l[j][q]).sum::<f64>();
                l[i][j] = if i == j { s.max(least).sqrt() } else { s / l[j][j] };
            }
            y[i] = (-left[a] - (0..i).map(|q| l[i][q] * y[q]).sum::<f64>()) / l[i][i];
        }
        for i in (0..some.len()).rev() { y[i] = (y[i] - (i + 1..some.len()).map(|q| l[q][i] * y[q]).sum::<f64>()) / l[i][i]; }
        push = [0.0; MOST];
        for (i, &a) in some.iter().enumerate() { push[a] = y[i]; }
        let mut same = true;
        for c in 0..m {
            let keep = if on[c] { push[c] > 0.0 } else { left[c] + (0..m).map(|e| w[c][e] * push[e]).sum::<f64>() < -1e-7 };
            if keep != on[c] { on[c] = keep; same = false; }
        }
        if same { break; }
    }
    push.map(|p| p.max(0.0))
}
/// Points beside each other: the one in the middle, and how far the others are from it.
struct Patch { points: Vec<u32>, middle: u32, wide: f64 }
/// The points of a slice that may touch a part soon, and how far the two may still go past each
/// other before others can, went in the last step, and have gone since each point's own room was
/// measured.
#[derive(Clone, Default)]
struct Beside { some: Vec<(u32, f64)>, room: f64, went: f64, spent: f64 }
/// Where every frame goes in a step if nothing keeps it, how hard it is to move off that by its
/// mass, how far its joints' forces run ahead of their stretch, and whether the step before the last counts.
/// And where it will be if it goes on as it went: nearer to where it goes, and so a better place to start from.
#[derive(Clone, Copy)]
struct Course { x: Each<P3>, q: Each<Q>, per: f64, ahead: f64, two: bool, start: (Each<P3>, Each<Q>) }
/// A step of `h` seconds worked out before it is known where its ends go: its equations, and what each
/// frame does for every move and turn of either end from where it was thought to be, and as they are there.
#[derive(Default)]
struct Ready { h: f64, grab: Option<Hand>, course: Option<Course>, equations: Equations, blocks: Blocks, far: Vec<[[f64; 13]; 6]>, at: [(P3, Q); 2] }
/// A move this large (in turns, or in the part's own width) changes the equations it was found with.
const LARGE: f64 = 0.02;
/// Each frame's stiffness, and that between it and the one before it.
#[derive(Default)]
struct Equations { diag: Vec<M6>, low: Vec<M6> }
/// What the part does to the frames at its ends in the step to come (force and moment about each frame's
/// middle), and by how much less for each move and turn of either, from where they would be.
pub(crate) struct Lean { pub force: [[f64; 6]; 2], pub stiff: [[M6; 2]; 2], pub at: [(P3, Q); 2] }
/// How far a frame or a part goes in a step, and how it turns.
type Go = (P3, P3);
/// Every joint at one moment: where, its axes and what it carries; and each frame: where, its axes.
/// How a joint's load answers a move of its two frames is worked out where it is asked for.
struct Carrying { joints: Each<(P3, M3, [f64; 6])>, x: Each<P3>, own: Each<M3>, loads: std::cell::RefCell<Each<Option<[M6; 2]>>> }
struct Before { h: f64, moved: Each<P3>, turned: Each<P3>, v: Each<P3>, spin: Each<P3>, strain: Each<[f64; 6]> }
impl Chain {
    /// The part where `place` puts it, its first end and (where it was measured as held) its far
    /// end each fixed to a part of the assembly.
    pub fn new(made: Measured, place: (Quat, V3), ends: [Option<usize>; 2], parts: &[Rigid]) -> Chain {
        let (q, at) = (unit(quat(place.0)), p3(place.1));
        let r = rows(q);
        let x: Each<P3> = made.mid.iter().map(|p| add(on(&r, *p), at)).collect();
        let n = x.len();
        let fix = |part: Option<usize>, i: usize| part.map(|k| { let to = back(unit(quat(parts[k].q))); (k, on(&rows(to), sub(x[i], p3(parts[k].pos))), times(to, q)) });
        let ends = [fix(ends[0], 0), if made.far_held { fix(ends[1], n - 1) } else { None }];
        let felt: Vec<Vert> = made.feel.iter().map(|f| made.felt(f)).collect();
        let sat = [0, 1].map(|e| match &ends[e] {
            Some((k, at, turn)) => {
                let i = if e == 0 { 0 } else { n - 1 };
                let r = rows(*turn);
                felt.iter().map(|v| parts[*k].shape.as_ref().map_or(0.0, |s| s.distance(v3f(add(*at, on(&r, sub(v.2, made.mid[i]))))).0.min(0.0) as f64)).collect()
            }
            None => vec![0.0; felt.len()],
        });
        // patches some four points across
        let cell = 5.0 * made.wall;
        let mut lots: std::collections::BTreeMap<(u32, [i32; 3]), Vec<u32>> = Default::default();
        for (i, v) in felt.iter().enumerate() { lots.entry((v.0, v.2.map(|a| (a / cell).floor() as i32))).or_default().push(i as u32); }
        let mut slices: Vec<(Vec<Patch>, f64)> = (1..n).map(|_| (vec![], 0.0)).collect();
        let away = |a: P3, b: P3| { let d = sub(a, b); dot(d, d).sqrt() };
        for ((j, _), points) in lots {
            let at = |i: &u32| felt[*i as usize].2;
            let mean = mul(points.iter().fold([0.0; 3], |a, i| add(a, at(i))), 1.0 / points.len() as f64);
            let middle = points.iter().copied().min_by(|a, b| away(at(a), mean).total_cmp(&away(at(b), mean))).unwrap_or(0);
            let (some, far) = &mut slices[j as usize];
            for i in &points { *far = far.max(away(at(i), made.joint[j as usize])); }
            some.push(Patch { wide: points.iter().map(|i| away(at(i), at(&middle))).fold(0.0, f64::max), points, middle });
        }
        let joined = [0, 1].map(|e| ends[e].as_ref().map(|e| e.0));
        let wide = slices.iter().map(|s| s.1).fold(made.wall, f64::max);
        Chain { felt, slices, wide, joined, beside: vec![], bore: [[0.0; 6]; 2], push: Each::all(n, [0.0; 6]), rubs: false, deep: 0.0, ready: None, sat, q: Each::all(n, q), v: Each::all(n, [0.0; 3]), spin: Each::all(n, [0.0; 3]), ends, strain: Each::all(n - 1, [0.0; 6]), load: Each::all(n - 1, [0.0; 6]), loss: made.loss, before: None, x, made }
    }
    pub fn frames(&self) -> usize { self.x.len() }
    /// Forgets what is beside it: other parts can be touched now than before.
    pub(crate) fn forget(&mut self) { self.beside.clear(); }
    /// How fast its fastest frame moves, m/s.
    pub fn speed(&self) -> f64 { self.v.iter().map(|v| dot(*v, *v).sqrt()).fold(0.0, |a, b| if a.is_nan() || a >= b { a } else { b }) }
    /// Joint `i` now: its middle, its axes, and how far it is stretched and turned in them.
    fn joint(&self, i: usize) -> (P3, M3, [f64; 6]) {
        let m = &self.made;
        let a = add(self.x[i], on(&rows(self.q[i]), sub(m.joint[i], m.mid[i])));
        let b = add(self.x[i + 1], on(&rows(self.q[i + 1]), sub(m.joint[i], m.mid[i + 1])));
        let r = rows(half(self.q[i], self.q[i + 1]));
        let (d, t) = (off(&r, sub(b, a)), off(&r, angle(times(self.q[i + 1], back(self.q[i])))));
        (mul(add(a, b), 0.5), r, [d[0], d[1], d[2], t[0], t[1], t[2]])
    }
    /// How joint `i`'s strain answers a move of each of its two frames, in the joint's axes.
    fn ways(x: &[P3], i: usize, at: P3, r: &M3) -> [M6; 2] {
        [i, i + 1].map(|j| {
            let s = if j == i { -1.0 } else { 1.0 };
            let arm = sub(at, x[j]);
            let mut w = [[0.0; 6]; 6];
            for c in 0..3 {
                let mut u = [0.0; 3]; u[c] = 1.0;
                let (d, t) = (off(r, u), off(r, cross(u, arm)));
                for a in 0..3 { w[a][c] = s * d[a]; w[a][c + 3] = s * t[a]; w[a + 3][c + 3] = s * d[a]; }
            }
            w
        })
    }
    /// Keeps the lists of what may touch when each slice goes `past` each part, from where the
    /// frames are `now`, having gone by `gone` already in this step.
    fn look(&mut self, now: &Carrying, past: &[f64], gone: &[f64], parts: &[Rigid]) {
        let wall = self.made.wall;
        if self.beside.len() != past.len() { self.beside = vec![Beside::default(); past.len()]; }
        for c in 0..past.len() {
            let went = self.beside[c].went;
            if self.beside[c].room - gone[c] > past[c] + 0.1 * wall { continue; }
            let reach = 0.5 * wall + 1.1 * past[c] + (4.0 * went).min(5.0 * wall);
            let (mut some, mut room) = (vec![], reach);
            if c + 1 == past.len() {
                for (k, (a, b, n)) in self.made.facing.iter().enumerate() {
                    let (a, b) = (&self.made.verts[*a as usize], &self.made.verts[*b as usize]);
                    let g = dot(sub(self.place(now, b), self.place(now, a)), on(&now.joints[a.0 as usize].1, *n));
                    if g < reach { some.push((k as u32, g)); }
                }
            } else {
                let (j, k) = (c / parts.len(), c % parts.len());
                if !self.feels(j, k, &parts[k]) { self.beside[c].room = f64::INFINITY; continue; }
                let gap = |p: P3| parts[k].distance(v3f(p)).0 as f64;
                // the slice as a whole first, then its patches; the walls may be flexed by a little
                room = gap(now.joints[j].0) - 1.2 * self.slices[j].1;
                if room < reach {
                    room = f64::INFINITY;
                    for patch in &self.slices[j].0 {
                        let whole = gap(self.place(now, &self.felt[patch.middle as usize])) - 1.2 * patch.wide;
                        if whole > reach { room = room.min(whole); continue; }
                        for i in &patch.points {
                            let g = gap(self.place(now, &self.felt[*i as usize]));
                            if g < reach { some.push((*i, g)); } else { room = room.min(g); }
                        }
                    }
                    if !some.is_empty() { room = reach; }
                }
            }
            self.beside[c] = Beside { some, room, went, spent: 0.0 };
        }
    }
    /// Whether slice `j` can touch part `k` at all.
    fn feels(&self, j: usize, k: usize, r: &Rigid) -> bool {
        r.collides && r.shape.is_some() && !self.slices[j].0.is_empty() && !(j == 0 && self.joined[0] == Some(k)) && !(j + 1 == self.slices.len() && self.joined[1] == Some(k))
    }
    /// How far any point of each slice goes past each part when the frames go by `go` and the parts
    /// by `moves`; last, how far any point goes at all.
    fn past(&self, now: &Carrying, go: &[Go], parts: &[Rigid], moves: &[Go]) -> Vec<f64> {
        let size = |v: P3| dot(v, v).sqrt();
        let mut all = Vec::with_capacity(self.slices.len() * parts.len() + 1);
        for (j, (_, far)) in self.slices.iter().enumerate() {
            let at = now.joints[j].0;
            let two = [j, j + 1].map(|i| (add(go[i].0, cross(go[i].1, sub(at, now.x[i]))), go[i].1));
            all.extend(parts.iter().zip(moves).map(|(r, m)| {
                if !r.collides { return 0.0; }
                let part = add(m.0, cross(m.1, sub(at, p3(r.pos))));
                two.iter().map(|t| size(sub(t.0, part)) + 1.2 * far * size(sub(t.1, m.1))).fold(0.0, f64::max)
            }));
        }
        all.push(go.iter().map(|g| size(g.0) + self.wide * size(g.1)).fold(0.0, f64::max));
        all
    }
    fn carrying(&self) -> Carrying {
        Carrying {
            joints: (0..self.x.len() - 1).map(|i| { let (at, r, e) = self.joint(i); (at, r, std::array::from_fn(|a| (0..6).map(|b| self.made.stiff[i][a][b] * e[b]).sum())) }).collect(),
            x: self.x,
            loads: Each::all(self.x.len() - 1, None).into(),
            own: self.q.iter().map(|q| rows(*q)).collect(),
        }
    }
    /// Where a point is, its wall flexed by what the part carries now.
    fn place(&self, now: &Carrying, (j, s, p, d): &Vert) -> P3 {
        let j = *j as usize;
        let mut to = on(&now.joints[j].1, std::array::from_fn(|a| (0..6).map(|l| d[a][l] * now.joints[j].2[l]).sum()));
        for (i, w) in [(j, 1.0 - s), (j + 1, *s)] { to = add(to, mul(add(now.x[i], on(&now.own[i], sub(*p, self.made.mid[i]))), w)); }
        to
    }
    /// How far a point goes along `way` for a move of each of its two frames. It goes with
    /// them, and flexes with the strain between them.
    fn answer(&self, now: &Carrying, (j, s, _, d): &Vert, p: P3, way: P3) -> Answer {
        let j = *j as usize;
        let (at, r, _) = &now.joints[j];
        let n = off(r, way);
        let by_load: [f64; 6] = std::array::from_fn(|l| (0..3).map(|a| n[a] * d[a][l]).sum());
        let load = *now.loads.borrow_mut()[j].get_or_insert_with(|| {
            let ways = Self::ways(&now.x, j, *at, r);
            std::array::from_fn(|k| std::array::from_fn(|a| std::array::from_fn(|q| (0..6).map(|b| self.made.stiff[j][a][b] * ways[k][b][q]).sum())))
        });
        (j, std::array::from_fn(|k| {
            let t = cross(sub(p, now.x[j + k]), way);
            let whole = [way[0], way[1], way[2], t[0], t[1], t[2]];
            let w = if k == 0 { 1.0 - s } else { *s };
            std::array::from_fn(|q| w * whole[q] + (0..6).map(|a| by_load[a] * load[k][a][q]).sum::<f64>())
        }))
    }
    /// Keeps walls from passing through each other and through parts: finds the pushes that leave
    /// no overlap and adds what they do to `d`, the rest of the move the step would make without
    /// them; the frames went by `go` since they were as in `now`, by `came` since the step began,
    /// and by `gone` past each part before `now`. Says how far they go past each part from `now` on, whether anything touched,
    /// and how deep its own walls are in each other if they do.
    #[allow(clippy::too_many_arguments)]
    fn part_walls(&mut self, blocks: &Blocks, held: &[bool], parts: &[Rigid], moves: &[Go], now: &Carrying, go: &[Go], came: &[Go], gone: &[f64], d: &mut [[[f64; 1]; 6]]) -> (Vec<f64>, bool, Option<f64>) {
        let n = self.x.len();
        let whole = |shift: &[[f64; 6]], d: &[[[f64; 1]; 6]]| -> Each<Go> { (0..n).map(|i| { let v = |r: usize| d[i][r][0] + shift[i][r]; (add(go[i].0, [v(0), v(1), v(2)]), add(go[i].1, [v(3), v(4), v(5)])) }).collect() };
        // Pulled hard against something, a light turn would go far in one step without the pushes,
        // and all of it seem about to touch. With those of the last step it goes about as far as it
        // really will; if it then goes further after all, it is done again with that in mind.
        let mut shift: Each<[f64; 6]> = Each::all(n, [0.0; 6]);
        if self.push.iter().flatten().any(|v| *v != 0.0) {
            let mut one: Each<[[f64; 1]; 6]> = self.push.iter().zip(held).map(|(h, held)| if *held { [[0.0]; 6] } else { h.map(|v| [v]) }).collect();
            blocks.solve(&mut one);
            shift = one.iter().map(|o| std::array::from_fn(|r| o[r][0])).collect();
        }
        let mut past = self.past(now, &whole(&shift, d), parts, moves);
        for turn in 0..4 {
            self.look(now, &past, gone, parts);
            let close = self.close(held, parts, now, go, gone, &past, d);
            // how far a point slides along a part in this step without any push, and which moves change that
            let slip = |t: &Touch, way: P3| {
                let (j, w) = self.answer(now, &self.felt[t.point as usize], t.at, way);
                let part = add(moves[t.part].0, cross(moves[t.part].1, sub(t.at, p3(parts[t.part].pos))));
                let mut far = -dot(part, way);
                let mut rows: Rows = Each::all(0, Default::default());
                for k in 0..2 {
                    let (i, w) = (j + k, w[k]);
                    far += dot([w[0], w[1], w[2]], came[i].0) + dot([w[3], w[4], w[5]], came[i].1);
                    if !held[i] { far += (0..6).map(|r| w[r] * d[i][r][0]).sum::<f64>(); rows.push((i, w)); }
                }
                (rows, far)
            };
            let (by, hold, touched, deep) = if close.is_empty() { (Each::all(n, [0.0; 6]), Each::all(n, [0.0; 6]), false, None) } else { self.push_apart(blocks, &close, &slip, &|k| parts[k].friction as f64) };
            let then = self.past(now, &whole(&by, d), parts, moves);
            if turn == 3 || then.iter().zip(&past).all(|(a, b)| *a <= b + 0.08 * self.made.wall) {
                for i in 0..n { for r in 0..6 { d[i][r][0] += by[i][r]; } }
                self.push = hold;
                return (then, touched, deep);
            }
            for (a, b) in past.iter_mut().zip(&then) { *a = a.max(1.2 * b); }
        }
        unreachable!()
    }
    /// The walls and points that would overlap after the move `go` and then `d`, of those that can
    /// touch when each slice goes `past` each part.
    #[allow(clippy::too_many_arguments)]
    fn close(&self, held: &[bool], parts: &[Rigid], now: &Carrying, go: &[Go], gone: &[f64], past: &[f64], d: &[[[f64; 1]; 6]]) -> Vec<Close> {
        let wall = self.made.wall;
        let mut close: Vec<Close> = vec![];
        let mut see = |gap: f64, group: [u32; 3], ways: &[(Answer, f64)], on: Option<Touch>| {
            let mut after = gap;
            let mut rows: Rows = Each::all(0, Default::default());
            for ((j, w), side) in ways { for k in 0..2 {
                let (i, w) = (j + k, w[k].map(|v| v * side));
                after += dot([w[0], w[1], w[2]], go[i].0) + dot([w[3], w[4], w[5]], go[i].1);
                if !held[i] { after += (0..6).map(|r| w[r] * d[i][r][0]).sum::<f64>(); rows.push((i, w)); }
            } }
            if after < 0.02 * wall && !rows.is_empty() { close.push(Close { gap, after, group, rows, on }); }
        };
        let own = self.beside.len() - 1;
        for (k, was) in &self.beside[own].some {
            if was - self.beside[own].spent - gone[own] > 2.0 * past[own] + 0.1 * wall { continue; }
            let (a, b, n) = &self.made.facing[*k as usize];
            let (a, b) = (&self.made.verts[*a as usize], &self.made.verts[*b as usize]);
            let way = on(&now.joints[a.0 as usize].1, *n);
            let (p, q) = (self.place(now, a), self.place(now, b));
            see(dot(sub(q, p), way), [u32::MAX, a.0 / 2, b.0 / 2], &[(self.answer(now, a, p, way), -1.0), (self.answer(now, b, q, way), 1.0)], None);
        }
        for (c, b) in self.beside[..own].iter().enumerate() { for (i, was) in &b.some {
            if was - b.spent - gone[c] > past[c] + 0.1 * wall { continue; }
            let (j, k) = (c / parts.len(), c % parts.len());
            let v = &self.felt[*i as usize];
            let p = self.place(now, v);
            let (gap, way) = parts[k].distance(v3f(p));
            if gap as f64 > past[c] + 0.1 * wall { continue; }
            // where it sat in the part it is fixed to when it was modeled, it may stay
            let sat = self.ends.iter().zip(&self.sat).filter(|(e, _)| e.as_ref().is_some_and(|e| e.0 == k)).map(|(_, s)| s[*i as usize]).fold(0.0, f64::min);
            see(gap as f64 - sat, [k as u32, j as u32, 0], &[(self.answer(now, v, p, p3(way)), 1.0)], Some(Touch { point: *i, part: k, at: p, way: p3(way) }));
        } }
        close
    }
    /// The pushes between the pairs in `close`, all solved together. It starts with the deepest of
    /// each pair of walls; what still overlaps then is added, until nothing does. Returns how the
    /// pushes move each frame, the pushes themselves on each frame, and as [`Chain::part_walls`].
    fn push_apart(&self, blocks: &Blocks, close: &[Close], slip: &dyn Fn(&Touch, P3) -> (Rows, f64), rough: &dyn Fn(usize) -> f64) -> Pushed {
        let wall = self.made.wall;
        let n = self.x.len();
        let touch = 0.03 / (self.made.young * wall);
        // an overlap is undone over a few steps, never as a blow
        let left: Vec<f64> = close.iter().map(|c| c.after + (-0.7 * wall - c.gap).max(0.0)).collect();
        // what each push does to every frame, four pushes at a time
        let mut moves: Vec<Each<[[f64; 4]; 6]>> = vec![];
        let mut taken: Vec<usize> = vec![];
        let (mut w, mut push, mut on) = ([[0.0f64; MOST]; MOST], [0.0f64; MOST], [false; MOST]);
        let mut shift: Each<[f64; 6]> = Each::all(n, [0.0; 6]);
        for _ in 0..8 {
            // the deepest of each pair of walls as things stand
            let mut worst: std::collections::HashMap<[u32; 3], (f64, usize)> = Default::default();
            for (k, c) in close.iter().enumerate() {
                let now = left[k] + c.rows.iter().map(|(i, w)| (0..6).map(|r| w[r] * shift[*i][r]).sum::<f64>()).sum::<f64>();
                if now < if taken.is_empty() { 0.0 } else { -0.03 * wall } { let e = worst.entry(c.group).or_insert((now, k)); if now < e.0 { *e = (now, k); } }
            }
            let mut more: Vec<(f64, usize)> = worst.into_values().filter(|(_, k)| !taken.contains(k)).collect();
            more.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            more.truncate((MOST - taken.len()).min(12));
            if more.is_empty() { break; }
            let from = taken.len();
            taken.extend(more.iter().map(|m| m.1));
            for lot in from / 4..taken.len().div_ceil(4) {
                let mut some = Each::all(n, [[0.0; 4]; 6]);
                for c in lot * 4..taken.len().min(lot * 4 + 4) { for (i, w) in close[taken[c]].rows.iter() { for r in 0..6 { some[*i][r][c % 4] += w[r]; } } }
                blocks.solve(&mut some);
                if lot < moves.len() { moves[lot] = some; } else { moves.push(some); }
            }
            let m = taken.len();
            for c in 0..m { for e in from.max(c)..m {
                let v: f64 = close[taken[c]].rows.iter().map(|(i, w)| (0..6).map(|r| w[r] * moves[e / 4][*i][r][e % 4]).sum::<f64>()).sum();
                w[c][e] = v;
                w[e][c] = v;
            } }
            for c in from..m { w[c][c] = 1.005 * w[c][c] + touch; on[c] = true; }
            let left: Vec<f64> = taken.iter().map(|k| left[*k]).collect();
            push = pushes(&w, &left, &mut on, touch * 1e-3);
            for i in 0..n { for r in 0..6 { shift[i][r] = (0..m).map(|c| moves[c / 4][i][r][c % 4] * push[c]).sum(); } }
        }
        // Bent past where its folds have room at all, a part cannot win: the deeper it is in
        // itself, the less it pushes, so that it settles there and does not shake.
        let m = taken.len();
        let own = |c: usize| close[taken[c]].group[0] == u32::MAX;
        let deep = (0..m).filter(|c| own(*c)).map(|c| -close[taken[c]].gap).fold(0.0, f64::max) / wall;
        let strong = self.made.young * wall * wall;
        // Caught where there is no way out, as on both sides of an edge at once, no push may throw it
        // much further than it came.
        let came = taken.iter().map(|k| -left[*k]).fold(0.0, f64::max);
        let most = |c: usize| (3.0 * came / w[c][c]).min(strong * if own(c) { (0.1 - 0.16 * (self.deep - 0.3)).clamp(0.012, 0.1) } else { 0.5 });
        for c in 0..m { push[c] = push[c].min(most(c)); }
        // Friction: at the hardest pushed points nothing slides along the part, unless that takes
        // more than their push allows.
        let mut grip: Vec<usize> = (0..m).filter(|c| push[*c] > 0.0 && close[taken[*c]].on.is_some()).collect();
        grip.sort_by(|a, b| push[*b].total_cmp(&push[*a]).then(a.cmp(b)));
        grip.truncate(6);
        let (mut along, mut drag) = (vec![], [0.0f64; 12]);
        let mut slid: Vec<Each<[[f64; 4]; 6]>> = vec![];
        if !grip.is_empty() {
            for c in &grip { if let Some(t) = &close[taken[*c]].on {
                let side = cross(t.way, if t.way[0].abs() < 0.6 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] });
                let side = mul(side, 1.0 / dot(side, side).sqrt());
                for way in [side, cross(t.way, side)] { along.push(slip(t, way)); }
            } }
            for lot in along.chunks(4) {
                let mut some = Each::all(n, [[0.0; 4]; 6]);
                for (c, (rows, _)) in lot.iter().enumerate() { for (i, w) in rows.iter() { for r in 0..6 { some[*i][r][c] += w[r]; } } }
                blocks.solve(&mut some);
                slid.push(some);
            }
            let g = along.len();
            let by = |rows: &[(usize, [f64; 6])], of: &[Each<[[f64; 4]; 6]>], c: usize| rows.iter().map(|(i, w)| (0..6).map(|r| w[r] * of[c / 4][*i][r][c % 4]).sum::<f64>()).sum::<f64>();
            let each: Vec<Vec<f64>> = along.iter().map(|(rows, _)| (0..g).map(|c| by(rows, &slid, c)).collect()).collect();
            let from: Vec<f64> = along.iter().map(|(rows, s)| s + (0..m).filter(|c| push[*c] > 0.0).map(|c| by(rows, &moves, c) * push[c]).sum::<f64>()).collect();
            for _ in 0..24 { for (q, c) in grip.iter().enumerate() {
                for a in [2 * q, 2 * q + 1] { drag[a] -= (from[a] + (0..g).map(|e| each[a][e] * drag[e]).sum::<f64>()) / (1.005 * each[a][a] + touch); }
                let (most, now) = (rough(close[taken[*c]].on.map_or(0, |t| t.part)) * push[*c], drag[2 * q].hypot(drag[2 * q + 1]));
                if now > most { drag[2 * q] *= most / now; drag[2 * q + 1] *= most / now; }
            } }
            // what the drag does to the pushes
            let left: Vec<f64> = taken.iter().map(|k| left[*k] + (0..g).map(|c| by(&close[*k].rows, &slid, c) * drag[c]).sum::<f64>()).collect();
            push = pushes(&w, &left, &mut on, touch * 1e-3);
            for c in 0..m { push[c] = push[c].min(most(c)); }
        }
        let mut hold: Each<[f64; 6]> = Each::all(n, [0.0; 6]);
        for c in 0..m { for (i, w) in close[taken[c]].rows.iter() { for r in 0..6 { hold[*i][r] += w[r] * push[c]; } } }
        for ((rows, _), f) in along.iter().zip(drag) { for (i, w) in rows.iter() { for r in 0..6 { hold[*i][r] += w[r] * f; } } }
        for i in 0..n { for r in 0..6 { shift[i][r] = (0..m).map(|c| moves[c / 4][i][r][c % 4] * push[c]).sum::<f64>() + (0..along.len()).map(|c| slid[c / 4][i][r][c % 4] * drag[c]).sum::<f64>(); } }
        (shift, hold, push.iter().any(|p| *p > 0.0), (0..m).any(|c| push[c] > 0.0 && own(c)).then_some(deep))
    }
    /// Puts joint `i`'s stiffness, `more` times, between its two frames.
    fn tie(&self, i: usize, at: P3, r: &M3, more: f64, diag: &mut [M6], low: &mut [M6]) {
        // moves and turns apart, in the assembly's axes: to stretch, and to bend
        let part = |a: usize, b: usize| -> M3 {
            let k = &self.made.stiff[i];
            let half: M3 = std::array::from_fn(|p| std::array::from_fn(|q| more * (0..3).map(|c| k[a + p][b + c] * r[q][c]).sum::<f64>()));
            std::array::from_fn(|p| std::array::from_fn(|q| (0..3).map(|c| r[p][c] * half[c][q]).sum()))
        };
        let (pull, both, bend) = (part(0, 0), part(0, 3), part(3, 3));
        // a turn of frame `j` also moves the joint, by it times the arm from there
        let arm = [0, 1].map(|j| sub(at, self.x[i + j]));
        let by: [[M3; 2]; 2] = arm.map(|arm| {
            let moved = |m: &M3, p: usize| cross(arm, m[p]);
            let push: M3 = std::array::from_fn(|p| add(moved(&pull, p), both[p]));
            let back: M3 = std::array::from_fn(|q| std::array::from_fn(|p| both[p][q]));
            [push, std::array::from_fn(|p| add(moved(&back, p), bend[p]))]
        });
        let put = |to: &mut M6, a: usize, b: usize, s: f64| {
            let [push, twist] = &by[b];
            let side = |q: usize| cross(arm[a], [push[0][q], push[1][q], push[2][q]]);
            let turned = [side(0), side(1), side(2)];
            for p in 0..3 { for q in 0..3 {
                to[p][q] += s * pull[p][q];
                to[p][q + 3] += s * push[p][q];
                to[p + 3][q] += s * by[a][0][q][p];
                to[p + 3][q + 3] += s * (turned[q][p] + twist[p][q]);
            } }
        };
        put(&mut diag[i], 0, 0, 1.0);
        put(&mut diag[i + 1], 1, 1, 1.0);
        low[i + 1] = [[0.0; 6]; 6];
        put(&mut low[i + 1], 1, 0, -1.0);
    }
    /// How moves of the two frames beside vertex `v` move it, and the first of them.
    fn on_vertex(&self, v: usize) -> Option<(usize, [[[f64; 6]; 3]; 2])> {
        let &(j, s, _, _) = self.made.verts.get(v)?;
        let (j, at) = (j as usize, p3(self.vertex(v)));
        Some((j, [(0, 1.0 - s), (1, s)].map(|(k, share)| {
            let arm = sub(at, self.x[j + k]);
            let mut w = [[0.0; 6]; 3];
            for c in 0..3 { let mut u = [0.0; 3]; u[c] = 1.0; let t = cross(u, arm); for a in 0..3 { w[a][c] = share * u[a]; w[a][c + 3] = share * t[a]; } }
            w
        })))
    }
    /// How far vertex `v` is from the nearest end that is held, on the straight part, m.
    pub(crate) fn from_end(&self, v: usize) -> f64 {
        let (m, Some(at)) = (&self.made.mid, self.made.verts.get(v)) else { return 0.0 };
        let on: P3 = std::array::from_fn(|a| m[at.0 as usize][a] * (1.0 - at.1) + m[at.0 as usize + 1][a] * at.1);
        self.ends.iter().zip([0, m.len() - 1]).filter(|(e, _)| e.is_some()).map(|(_, i)| { let d = sub(on, m[i]); dot(d, d).sqrt() }).fold(f64::INFINITY, f64::min)
    }
    /// How far vertex `v` gives way to a pull of 1 N, the way it gives most, as the part is bent now, m.
    pub(crate) fn give(&self, v: usize) -> f64 {
        let n = self.x.len();
        let Some((j, ways)) = self.on_vertex(v) else { return 0.0 };
        let (mut diag, mut low, mut go) = (vec![[[0.0; 6]; 6]; n], vec![[[0.0; 6]; 6]; n], vec![[[0.0; 3]; 6]; n]);
        for i in 0..n - 1 { let (at, r, _) = self.joint(i); self.tie(i, at, &r, 1.0, &mut diag, &mut low); }
        for k in 0..2 { for a in 0..6 { for c in 0..3 { go[j + k][a][c] = ways[k][c][a]; } } }
        fasten(&self.held(), &mut diag, &mut low, &mut go);
        Blocks::new(&diag, &low).solve(&mut go);
        (0..3).map(|c| (0..3).map(|b| (0..2).map(|k| (0..6).map(|a| ways[k][b][a] * go[j + k][a][c]).sum::<f64>()).sum::<f64>().powi(2)).sum::<f64>().sqrt()).fold(0.0, f64::max)
    }
    /// Where everything would go on its own in a step of `h` seconds. With the step before known the
    /// two are used together, which hardly takes anything out of a ringing spring; one alone calms it.
    fn course(&self, h: f64, gravity: V3, keep: f64) -> Course {
        let before = self.before.as_ref().filter(|b| (b.h - h).abs() < 1e-9 * h);
        let fall = p3(gravity);
        let (mut x, mut q, mut start) = (self.x, self.q, (self.x, self.q));
        for i in 0..x.len() {
            // the last step's move, and by as much more as that was more than the one before it
            let on = |v: P3, was: Option<P3>| was.map_or_else(|| mul(v, h), |w| sub(mul(v, 2.0 * h), w));
            start.0[i] = add(start.0[i], on(self.v[i], before.map(|b| b.moved[i])));
            start.1[i] = unit(times(turn(on(self.spin[i], before.map(|b| b.turned[i]))), start.1[i]));
            let (v, spin) = (mul(self.v[i], keep), mul(self.spin[i], keep));
            let (go, spin) = match before {
                Some(b) => {
                    let (a, c, g) = (8.0 / 9.0 * h, -2.0 / 9.0 * h * keep, 4.0 / 9.0 * h * h);
                    let on = |was: P3, v: P3, w: P3| add(mul(was, 1.0 / 3.0), add(mul(v, a), mul(w, c)));
                    (add(on(b.moved[i], v, b.v[i]), mul(fall, g)), on(b.turned[i], spin, b.spin[i]))
                }
                None => (add(mul(v, h), mul(fall, h * h)), mul(spin, h)),
            };
            x[i] = add(x[i], go);
            q[i] = unit(times(turn(spin), q[i]));
        }
        let some = if before.is_some() { [2.25, 1.5] } else { [1.0, 1.0] };
        Course { x, q, per: some[0] / (h * h), ahead: some[1] * self.loss * if self.rubs { 6.0 } else { 1.0 } / h, two: before.is_some(), start }
    }
    /// Puts the ends that are held where the parts that hold them have them.
    fn hold(&mut self, parts: &[Rigid]) {
        for (e, i) in self.ends.iter().zip([0, self.x.len() - 1]) { if let Some((k, at, q)) = e {
            let to = unit(quat(parts[*k].q));
            self.x[i] = add(p3(parts[*k].pos), on(&rows(to), *at));
            self.q[i] = times(to, *q);
        } }
    }
    /// What keeps frame `i` on its course: how hard it is to move off it, and what brings it back.
    fn inert(&self, c: &Course, i: usize) -> (M6, [f64; 6]) {
        let r = rows(self.q[i]);
        let (dx, dq) = (sub(c.x[i], self.x[i]), angle(times(c.q[i], back(self.q[i]))));
        let m = &self.made;
        let (mut k, mut f) = ([[0.0; 6]; 6], [0.0; 6]);
        for a in 0..3 { k[a][a] = m.mass[i] * c.per; f[a] = m.mass[i] * c.per * dx[a]; }
        let turned: M3 = std::array::from_fn(|a| std::array::from_fn(|b| (0..3).map(|c| r[a][c] * (0..3).map(|d| m.inertia[i][c][d] * r[b][d]).sum::<f64>()).sum::<f64>() * c.per));
        for a in 0..3 { for b in 0..3 { k[a + 3][b + 3] = turned[a][b]; } f[a + 3] = dot(turned[a], dq); }
        (k, f)
    }
    /// Joint `i` now, and what it does to its two frames: it pulls them together, at the middle between them.
    fn pulls(&self, c: &Course, i: usize) -> (P3, M3, [[f64; 6]; 2]) {
        let (at, r, e) = self.joint(i);
        let k = &self.made.stiff[i];
        let before = self.before.as_ref().filter(|_| c.two);
        let ask: [f64; 6] = std::array::from_fn(|a| e[a] + c.ahead * (e[a] - self.strain[i][a]) - before.map_or(0.0, |b| c.ahead / 3.0 * (self.strain[i][a] - b.strain[i][a])));
        let f: [f64; 6] = std::array::from_fn(|a| (0..6).map(|b| k[a][b] * ask[b]).sum());
        let (push, twist) = (on(&r, [f[0], f[1], f[2]]), on(&r, [f[3], f[4], f[5]]));
        (at, r, [(0, 1.0), (1, -1.0)].map(|(j, s)| {
            let t = add(twist, cross(sub(at, self.x[i + j]), push));
            [s * push[0], s * push[1], s * push[2], s * t[0], s * t[1], s * t[2]]
        }))
    }
    /// What each frame's move does to it and to the next, and what moves it, as they all are now on
    /// the course `c`.
    fn equations(&self, c: &Course, grab: Option<Hand>, Equations { diag, low }: &mut Equations) -> Each<[[f64; 1]; 6]> {
        let n = self.x.len();
        let mut rhs = Each::all(n, [[0.0; 1]; 6]);
        diag.clear();
        low.resize(n, [[0.0; 6]; 6]);
        for i in 0..n { let (k, f) = self.inert(c, i); diag.push(k); rhs[i] = f.map(|f| [f]); }
        for i in 0..n - 1 {
            let (at, r, f) = self.pulls(c, i);
            self.tie(i, at, &r, 1.0 + c.ahead, diag, low);
            for j in 0..2 { for a in 0..6 { rhs[i + j][a][0] += f[j][a]; } }
        }
        if let Some(hand @ Hand { vert, strength, .. }) = grab { if let Some((j, ways)) = self.on_vertex(vert) {
            let d = self.to_hand(&hand);
            for k in 0..2 { for a in 0..6 {
                rhs[j + k][a][0] += strength * (0..3).map(|c| ways[k][c][a] * d[c]).sum::<f64>();
                for b in 0..6 { diag[j + k][a][b] += strength * (0..3).map(|c| ways[k][c][a] * ways[k][c][b]).sum::<f64>(); }
            } }
            for a in 0..6 { for b in 0..6 { low[j + 1][a][b] += strength * (0..3).map(|c| ways[1][c][a] * ways[0][c][b]).sum::<f64>(); } }
        } }
        rhs
    }
    /// What moves each frame, as they all are now on the course `c`: the last of their [`Chain::equations`].
    fn moved_by(&self, c: &Course, grab: Option<Hand>) -> Each<[[f64; 1]; 6]> {
        let n = self.x.len();
        let mut rhs: Each<[[f64; 1]; 6]> = (0..n).map(|i| self.inert(c, i).1.map(|f| [f])).collect();
        for i in 0..n - 1 { let f = self.pulls(c, i).2; for j in 0..2 { for a in 0..6 { rhs[i + j][a][0] += f[j][a]; } } }
        if let Some((hand, (j, ways))) = grab.and_then(|g| Some((g, self.on_vertex(g.vert)?))) {
            let d = self.to_hand(&hand);
            for k in 0..2 { for a in 0..6 { rhs[j + k][a][0] += hand.strength * (0..3).map(|c| ways[k][c][a] * d[c]).sum::<f64>(); } }
        }
        rhs
    }
    /// The way its vertex is pulled by a hand, no longer than the hand is strong.
    fn to_hand(&self, hand: &Hand) -> P3 { let d = sub(p3(hand.to), p3(self.vertex(hand.vert))); mul(d, hand.far / dot(d, d).sqrt().max(hand.far)) }
    /// Which frames are held.
    fn held(&self) -> Each<bool> { let n = self.x.len(); (0..n).map(|i| (i == 0 && self.ends[0].is_some()) || (i == n - 1 && self.ends[1].is_some())).collect() }
    /// How the part will answer its holds in the step of `h` seconds to come, were `parts` where they
    /// are now after it: everything between its ends worked out for any small move of the two, its own
    /// weight and swing with it. What holds it can then be solved with it as one, and does not get its
    /// force a step late.
    pub(crate) fn lean(&mut self, h: f64, gravity: V3, keep: f64, parts: &[Rigid], grab: Option<Hand>) -> Lean {
        let n = self.x.len();
        let c = self.course(h, gravity, keep);
        let was = (std::mem::replace(&mut self.x, c.start.0), std::mem::replace(&mut self.q, c.start.1));
        self.hold(parts);
        let mut ready = self.ready.take().unwrap_or_default();
        let Ready { equations, blocks, far, .. } = &mut *ready;
        let rhs = self.equations(&c, grab, equations);
        let Equations { diag, low } = equations;
        let (ends, held) = ([0, n - 1], self.held());
        // the rest of the part, for a move of either end each way, and as it is
        far.clear();
        far.resize(n, [[0.0; 13]; 6]);
        for i in 0..n { for a in 0..6 { far[i][a][12] = rhs[i][a][0]; } }
        for a in 0..6 { for b in 0..6 {
            if held[0] { far[1][a][b] -= low[1][a][b]; }
            if held[n - 1] { far[n - 2][a][6 + b] -= low[n - 1][b][a]; }
        } }
        let mut lean = Lean { force: [[0.0; 6]; 2], stiff: [[[[0.0; 6]; 6]; 2]; 2], at: ends.map(|i| (self.x[i], self.q[i])) };
        let (own, to) = (ends.map(|i| diag[i]), [low[1], low[n - 1]]);
        fasten(&held, diag, low, far);
        blocks.factor(diag, low);
        blocks.solve(far);
        for (e, (i, next)) in [(0, 1), (n - 1, n - 2)].into_iter().enumerate() { if held[i] { for a in 0..6 {
            // what the frame beside the end does to it
            let by = |q: usize| if e == 0 { to[0][q][a] } else { to[1][a][q] };
            lean.force[e][a] = rhs[i][a][0] - (0..6).map(|q| by(q) * far[next][q][12]).sum::<f64>();
            for f in 0..2 { if held[ends[f]] { for b in 0..6 {
                lean.stiff[e][f][a][b] = if e == f { own[e][a][b] } else { 0.0 } + (0..6).map(|q| by(q) * far[next][q][6 * f + b]).sum::<f64>();
            } } }
        } } }
        (self.x, self.q) = was;
        (ready.h, ready.grab, ready.course, ready.at) = (h, grab, Some(c), lean.at);
        self.ready = Some(ready);
        lean
    }
    /// How its two ends were moved off where they were in `lean`, and what the part did to them in the
    /// last step.
    pub(crate) fn leant(&self, lean: &Lean) -> [([f64; 6], [f64; 6]); 2] {
        let ends = [0, self.x.len() - 1];
        std::array::from_fn(|e| {
            let (d, t) = (sub(self.x[ends[e]], lean.at[e].0), angle(times(self.q[ends[e]], back(lean.at[e].1))));
            ([d[0], d[1], d[2], t[0], t[1], t[2]], self.bore[e])
        })
    }
    /// One step of `h` seconds, with a hand on it or none.
    pub(crate) fn step(&mut self, h: f64, gravity: V3, keep: f64, parts: &[Rigid], grab: Option<Hand>) {
        let n = self.x.len();
        let start = self.carrying();
        let was_q = self.q;
        // how far each part goes in this step
        let moves: Vec<Go> = parts.iter().map(|r| { let (d, t) = r.gone(); (p3(d), p3(t)) }).collect();
        let held = self.held();
        let mut ready = self.ready.take().unwrap_or_default();
        let asked = ready.course.take().filter(|_| ready.h == h && ready.grab == grab);
        let (mut known, free) = (asked.is_some(), asked.unwrap_or_else(|| self.course(h, gravity, keep)));
        (self.x, self.q) = free.start;
        self.hold(parts);
        for v in self.v.iter_mut().chain(self.spin.iter_mut()) { *v = mul(*v, keep); }
        let (mut knocked, mut rubs, mut deep) = (false, false, 0.0);
        let mut past = vec![0.0; self.slices.len() * parts.len() + 1];
        // the ends went nearly where `lean` was told, and its answer has what the rest does for the little between
        let mut done: Option<Each<[[f64; 1]; 6]>> = known.then(|| {
            let r = &ready;
            let ends = [(0, 0), (n - 1, 1)].map(|(i, e)| (sub(self.x[i], r.at[e].0), angle(times(self.q[i], back(r.at[e].1)))));
            let off: [f64; 12] = std::array::from_fn(|b| { let (d, t) = ends[b / 6]; if b % 6 < 3 { d[b % 6] } else { t[b % 6 - 3] } });
            r.far.iter().map(|f| std::array::from_fn(|a| [f[a][12] + (0..12).map(|b| f[a][b] * off[b]).sum::<f64>()])).collect()
        });
        for round in 0..2 {
            let Ready { equations, blocks, .. } = &mut *ready;
            let mut rhs = done.take().unwrap_or_else(|| {
                let mut rhs = if known { self.moved_by(&free, grab) } else { self.equations(&free, grab, equations) };
                if !known { fasten(&held, &mut equations.diag, &mut equations.low, &mut rhs); blocks.factor(&equations.diag, &equations.low); }
                for (r, _) in rhs.iter_mut().zip(held.iter()).filter(|(_, held)| **held) { *r = [[0.0]; 6]; }
                blocks.solve(&mut rhs);
                rhs
            });
            let mut most = 0.0f64;
            let came: Each<Go> = (0..n).map(|i| (sub(self.x[i], start.x[i]), angle(times(self.q[i], back(was_q[i]))))).collect();
            let (then, touched, into) = if round == 0 {
                // From where everything was: a light turn pulled hard can go further in one step
                // than a wire is thick, and must be stopped on the side it came from.
                self.part_walls(blocks, &held, parts, &moves, &start, &came, &came, &past, &mut rhs)
            } else { self.part_walls(blocks, &held, parts, &moves, &self.carrying(), &Each::<Go>::all(n, Default::default()), &came, &past, &mut rhs) };
            for (a, b) in past.iter_mut().zip(then) { *a += b; }
            knocked |= touched;
            rubs |= into.is_some();
            deep = into.unwrap_or(0.0);
            for i in 0..n { if !held[i] {
                let (d, t) = ([rhs[i][0][0], rhs[i][1][0], rhs[i][2][0]], [rhs[i][3][0], rhs[i][4][0], rhs[i][5][0]]);
                self.x[i] = add(self.x[i], d);
                self.q[i] = unit(times(turn(mul(t, 0.5 / dot(t, t).sqrt().max(0.5))), self.q[i]));
                most = most.max(dot(d, d).sqrt() / self.wide + dot(t, t).sqrt());
            } }
            // so small a move is exact already; with more left over, a part light for its stiffness trembles for good
            if !touched && most < 0.0002 { break; }
            known = most < LARGE;
        }
        for (e, (i, j, side)) in [(0, 0, 0), (n - 1, n - 2, 1)].into_iter().enumerate() {
            let (own, by) = (self.inert(&free, i).1, self.pulls(&free, j).2[side]);
            self.bore[e] = std::array::from_fn(|a| own[a] + by[a]);
        }
        self.ready = Some(ready);
        let before = self.before.take().filter(|_| free.two);
        self.rubs = rubs;
        self.deep += (deep - self.deep) * 0.03;
        let moved: Each<P3> = (0..n).map(|i| sub(self.x[i], start.x[i])).collect();
        let turned: Each<P3> = (0..n).map(|i| angle(times(self.q[i], back(was_q[i])))).collect();
        for (b, p) in self.beside.iter_mut().zip(&past) { b.room -= p; b.spent += p; b.went = *p; }
        let speed = |now: &[P3], was: Option<&Each<P3>>| -> Each<P3> { match was {
            Some(w) if !knocked => now.iter().zip(w.iter()).map(|(a, b)| mul(sub(mul(*a, 1.5), mul(*b, 0.5)), 1.0 / h)).collect(),
            _ => now.iter().map(|a| mul(*a, 1.0 / h)).collect(),
        } };
        let v = std::mem::replace(&mut self.v, speed(&moved, before.as_ref().map(|b| &b.moved)));
        let spin = std::mem::replace(&mut self.spin, speed(&turned, before.as_ref().map(|b| &b.turned)));
        self.before = (!knocked).then(|| Before { h, moved, turned, v, spin, strain: self.strain });
        for i in 0..n - 1 {
            let (_, _, e) = self.joint(i);
            self.strain[i] = e;
            self.load[i] = std::array::from_fn(|a| (0..6).map(|b| self.made.stiff[i][a][b] * e[b]).sum());
        }
    }
    /// The force and moment joint `i` carries, in the assembly's axes, and where.
    pub fn carried(&self, i: usize) -> (P3, P3, P3) {
        let (at, r, _) = self.joint(i);
        let f = &self.load[i];
        (at, on(&r, [f[0], f[1], f[2]]), on(&r, [f[3], f[4], f[5]]))
    }
    pub(crate) fn vertex(&self, v: usize) -> V3 {
        let (j, s, p, d) = &self.made.verts[v];
        let j = *j as usize;
        let mut to = [0.0; 3];
        for (i, w) in [(j, 1.0 - s), (j + 1, *s)] { to = add(to, mul(add(self.x[i], on(&rows(self.q[i]), sub(*p, self.made.mid[i]))), w)); }
        let bulge: P3 = std::array::from_fn(|a| (0..6).map(|l| d[a][l] * self.load[j][l]).sum());
        v3f(add(to, on(&rows(half(self.q[j], self.q[j + 1])), bulge)))
    }
    pub(crate) fn pose(&self, out: &mut Vec<V3>) {
        // each frame's and joint's axes once, for all of their vertices
        let own: Each<M3> = self.q.iter().map(|q| rows(*q)).collect();
        let mids: Each<M3> = (1..self.q.len()).map(|i| rows(half(self.q[i - 1], self.q[i]))).collect();
        out.extend(self.made.verts.iter().map(|(j, s, p, d)| {
            let j = *j as usize;
            let mut to = [0.0; 3];
            for (i, w) in [(j, 1.0 - s), (j + 1, *s)] { to = add(to, mul(add(self.x[i], on(&own[i], sub(*p, self.made.mid[i]))), w)); }
            let bulge: P3 = std::array::from_fn(|a| (0..6).map(|l| d[a][l] * self.load[j][l]).sum());
            v3f(add(to, on(&mids[j], bulge)))
        }));
    }
}
