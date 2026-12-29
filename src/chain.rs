//! A part run live from its measured frames ([`crate::fine`]): neighbours are joined by the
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
fn turn(v: P3) -> Q { let a = dot(v, v).sqrt(); let s = if a > 1e-9 { (a / 2.0).sin() / a } else { 0.5 }; [v[0] * s, v[1] * s, v[2] * s, (a / 2.0).cos()] }
/// The turn as its axis times its angle, the short way round.
fn angle(q: Q) -> P3 {
    let q = if q[3] < 0.0 { q.map(|x| -x) } else { q };
    let s = dot([q[0], q[1], q[2]], [q[0], q[1], q[2]]).sqrt();
    mul([q[0], q[1], q[2]], if s > 1e-9 { 2.0 * s.atan2(q[3]) / s } else { 2.0 })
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

/// A live part. Positions and turns are those of its frames; a turn is counted from the part as
/// it was modeled.
pub struct Chain {
    made: Measured,
    x: Vec<P3>, q: Vec<Q>, v: Vec<P3>, spin: Vec<P3>,
    /// What each held end is fixed to, and where on it.
    ends: [Option<(usize, P3, Q)>; 2],
    /// Each joint's strain and load in its own axes, after the last step.
    strain: Vec<[f64; 6]>, load: Vec<[f64; 6]>,
    /// Seconds by which a joint's force runs ahead of its stretch: the rubber's own loss.
    pub loss: f64,
}
impl Chain {
    /// The part where `place` puts it, its first end and (where it was measured as held) its far
    /// end each fixed to a part of the assembly.
    pub fn new(made: Measured, place: (Quat, V3), ends: [Option<usize>; 2], parts: &[Rigid]) -> Chain {
        let (q, at) = (unit(quat(place.0)), p3(place.1));
        let r = rows(q);
        let x: Vec<P3> = made.mid.iter().map(|p| add(on(&r, *p), at)).collect();
        let n = x.len();
        let fix = |part: Option<usize>, i: usize| part.map(|k| { let to = back(unit(quat(parts[k].q))); (k, on(&rows(to), sub(x[i], p3(parts[k].pos))), times(to, q)) });
        let ends = [fix(ends[0], 0), if made.far_held { fix(ends[1], n - 1) } else { None }];
        Chain { q: vec![q; n], v: vec![[0.0; 3]; n], spin: vec![[0.0; 3]; n], ends, strain: vec![[0.0; 6]; n - 1], load: vec![[0.0; 6]; n - 1], loss: 0.001, x, made }
    }
    pub fn frames(&self) -> usize { self.x.len() }
    /// How fast its fastest frame moves, m/s.
    pub fn speed(&self) -> f64 { self.v.iter().map(|v| dot(*v, *v).sqrt()).fold(0.0, f64::max) }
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
    fn ways(&self, i: usize, at: P3, r: &M3) -> [M6; 2] {
        [i, i + 1].map(|j| {
            let s = if j == i { -1.0 } else { 1.0 };
            let arm = sub(at, self.x[j]);
            let mut w = [[0.0; 6]; 6];
            for c in 0..3 {
                let mut u = [0.0; 3]; u[c] = 1.0;
                let (d, t) = (off(r, u), off(r, cross(u, arm)));
                for a in 0..3 { w[a][c] = s * d[a]; w[a][c + 3] = s * t[a]; w[a + 3][c + 3] = s * d[a]; }
            }
            w
        })
    }
    /// Keeps walls that face each other from passing through: finds the pushes between them that
    /// leave no overlap and adds what they do to `d`, the move the step would make without them.
    fn part_walls(&self, blocks: &Blocks, held: &[bool], d: &mut [[[f64; 1]; 6]]) {
        const MOST: usize = 32;
        if self.made.facing.is_empty() { return; }
        // every joint as it is now, with what it carries; a wall flexes with that
        let joints: Vec<(P3, M3, [f64; 6])> = (0..self.x.len() - 1).map(|i| { let (at, r, e) = self.joint(i); (at, r, std::array::from_fn(|a| (0..6).map(|b| self.made.stiff[i][a][b] * e[b]).sum())) }).collect();
        let own: Vec<M3> = self.q.iter().map(|q| rows(*q)).collect();
        let place_of = |v: u32| {
            let (j, s, p, d) = &self.made.verts[v as usize];
            let j = *j as usize;
            let mut to = on(&joints[j].1, std::array::from_fn(|a| (0..6).map(|l| d[a][l] * joints[j].2[l]).sum()));
            for (i, w) in [(j, 1.0 - s), (j + 1, *s)] { to = add(to, mul(add(self.x[i], on(&own[i], sub(*p, self.made.mid[i]))), w)); }
            to
        };
        let mut close: Vec<(f64, u32)> = self.made.facing.iter().enumerate().filter_map(|(k, (a, b, n))| {
            let n = on(&joints[self.made.verts[*a as usize].0 as usize].1, *n);
            let gap = dot(sub(place_of(*b), place_of(*a)), n);
            (gap < 0.0003).then_some((gap, k as u32))
        }).collect();
        if close.is_empty() { return; }
        close.sort_by(|a, b| a.0.total_cmp(&b.0));
        // three of each pair of walls: the closest, then those farthest from the ones taken
        let place = |k: u32| self.made.verts[self.made.facing[k as usize].0 as usize].2;
        let walls = |k: u32| { let (a, b, _) = self.made.facing[k as usize]; (self.made.verts[a as usize].0 / 2, self.made.verts[b as usize].0 / 2) };
        let mut few: Vec<(f64, u32)> = vec![];
        let mut done = std::collections::HashSet::new();
        for (gap, k) in &close {
            if few.len() + 3 > MOST { break; }
            if !done.insert(walls(*k)) { continue; }
            few.push((*gap, *k));
            let first = few.len() - 1;
            for _ in 0..2 {
                let room = |c: u32| few[first..].iter().map(|f| { let d = sub(place(c), place(f.1)); dot(d, d) }).fold(f64::INFINITY, f64::min);
                let next = close.iter().filter(|c| walls(c.1) == walls(*k)).map(|c| (room(c.1), *c)).max_by(|a, b| a.0.total_cmp(&b.0));
                if let Some((far, c)) = next { if far > 0.0 { few.push(c); } }
            }
        }
        let close = few;
        let n = self.x.len();
        let mut ways = vec![[[0.0; MOST]; 6]; n];
        for (c, (_, k)) in close.iter().enumerate() {
            let (a, b, way) = &self.made.facing[*k as usize];
            let way = on(&joints[self.made.verts[*a as usize].0 as usize].1, *way);
            for (v, side) in [(*a, -1.0), (*b, 1.0)] {
                // the vertex goes with its two frames, and flexes with the strain between them
                let (j, s, _, d) = &self.made.verts[v as usize];
                let (j, p) = (*j as usize, place_of(v));
                let (at, r, _) = &joints[j];
                let n = off(r, way);
                let by_load: [f64; 6] = std::array::from_fn(|l| (0..3).map(|a| n[a] * d[a][l]).sum());
                let flex: [f64; 6] = std::array::from_fn(|b| (0..6).map(|a| by_load[a] * self.made.stiff[j][a][b]).sum());
                let answer = self.ways(j, *at, r);
                for (k, w) in [(0, 1.0 - s), (1, *s)] {
                    if held[j + k] { continue; }
                    let t = cross(sub(p, self.x[j + k]), way);
                    let whole = [way[0], way[1], way[2], t[0], t[1], t[2]];
                    for q in 0..6 { ways[j + k][q][c] += side * (w * whole[q] + (0..6).map(|a| flex[a] * answer[k][a][q]).sum::<f64>()); }
                }
            }
        }
        let mut moves = ways.clone();
        blocks.solve(&mut moves);
        let m = close.len();
        let touch = 0.03 / (self.made.young * self.made.wall);
        let mut w = [[0.0; MOST]; MOST];
        let mut gap = [0.0; MOST];
        for c in 0..m { gap[c] = close[c].0.max(-0.001); }
        for i in 0..n { for r in 0..6 { for c in 0..m {
            let v = ways[i][r][c];
            if v == 0.0 { continue; }
            gap[c] += v * d[i][r][0];
            for e in 0..m { w[c][e] += v * moves[i][r][e]; }
        } } }
        let mut push = [0.0f64; MOST];
        for c in 0..m { w[c][c] += touch; }
        // the walls that push: solved together, those that would pull let go, those that still
        // overlap added, until neither is left
        let mut on: Vec<bool> = (0..m).map(|c| gap[c] < 0.0).collect();
        for _ in 0..12 {
            let some: Vec<usize> = (0..m).filter(|c| on[*c]).collect();
            let mut l = [[0.0; MOST]; MOST];
            let mut y = [0.0; MOST];
            for (i, &a) in some.iter().enumerate() {
                for (j, &b) in some[..=i].iter().enumerate() {
                    let s = w[a][b] - (0..j).map(|q| l[i][q] * l[j][q]).sum::<f64>();
                    l[i][j] = if i == j { s.max(touch * 1e-3).sqrt() } else { s / l[j][j] };
                }
                y[i] = (-gap[a] - (0..i).map(|q| l[i][q] * y[q]).sum::<f64>()) / l[i][i];
            }
            for i in (0..some.len()).rev() { y[i] = (y[i] - (i + 1..some.len()).map(|q| l[q][i] * y[q]).sum::<f64>()) / l[i][i]; }
            push = [0.0; MOST];
            for (i, &a) in some.iter().enumerate() { push[a] = y[i]; }
            let mut same = true;
            for c in 0..m {
                let keep = if on[c] { push[c] > 0.0 } else { gap[c] + (0..m).map(|e| w[c][e] * push[e]).sum::<f64>() < -1e-7 };
                if keep != on[c] { on[c] = keep; same = false; }
            }
            if same { break; }
        }
        // Bent past where its folds have room at all, a part cannot win: the deeper it is in
        // itself, the less it pushes, so that it settles there and does not shake.
        let wall = self.made.wall;
        let deep = close.iter().map(|c| -c.0).fold(0.0, f64::max) / wall;
        let cap = self.made.young * wall * wall * (0.1 - 0.16 * (deep - 0.3)).clamp(0.012, 0.1);
        for p in &mut push { *p = p.clamp(0.0, cap); }
        for i in 0..n { for r in 0..6 { for c in 0..m { d[i][r][0] += moves[i][r][c] * push[c]; } } }
    }
    /// One step of `h` seconds. `grab` pulls a vertex to a point, as a spring of 250 N/m.
    pub(crate) fn step(&mut self, h: f64, gravity: V3, keep: f64, parts: &[Rigid], grab: Option<(usize, V3)>) {
        let n = self.x.len();
        let (was_x, was_q) = (self.x.clone(), self.q.clone());
        let mut held = vec![false; n];
        for i in 0..n {
            self.v[i] = mul(add(self.v[i], mul(p3(gravity), h)), keep);
            self.x[i] = add(self.x[i], mul(self.v[i], h));
            self.q[i] = unit(times(turn(mul(self.spin[i], h * keep)), self.q[i]));
        }
        for (e, i) in self.ends.iter().zip([0, n - 1]) { if let Some((k, at, q)) = e {
            let to = unit(quat(parts[*k].q));
            self.x[i] = add(p3(parts[*k].pos), on(&rows(to), *at));
            self.q[i] = times(to, *q);
            held[i] = true;
        } }
        let (to_x, to_q) = (self.x.clone(), self.q.clone());
        let per = 1.0 / (h * h);
        let ahead = self.loss / h;
        for _ in 0..2 {
            let (mut diag, mut low) = (vec![[[0.0; 6]; 6]; n], vec![[[0.0; 6]; 6]; n]);
            let mut rhs = vec![[[0.0; 1]; 6]; n];
            // staying on course
            for i in 0..n {
                let r = rows(self.q[i]);
                let (dx, dq) = (sub(to_x[i], self.x[i]), angle(times(to_q[i], back(self.q[i]))));
                let m = &self.made;
                for a in 0..3 { diag[i][a][a] = m.mass[i] * per; rhs[i][a][0] = m.mass[i] * per * dx[a]; }
                let turned: M3 = std::array::from_fn(|a| std::array::from_fn(|b| (0..3).map(|c| r[a][c] * (0..3).map(|d| m.inertia[i][c][d] * r[b][d]).sum::<f64>()).sum::<f64>() * per));
                for a in 0..3 { for b in 0..3 { diag[i][a + 3][b + 3] = turned[a][b]; } rhs[i][a + 3][0] = dot(turned[a], dq); }
            }
            // every joint pulls its two frames together, at the middle between them
            for i in 0..n - 1 {
                let (at, r, e) = self.joint(i);
                let k = &self.made.stiff[i];
                let ask: [f64; 6] = std::array::from_fn(|a| e[a] + ahead * (e[a] - self.strain[i][a]));
                let f: [f64; 6] = std::array::from_fn(|a| (0..6).map(|b| k[a][b] * ask[b]).sum());
                let (push, twist) = (on(&r, [f[0], f[1], f[2]]), on(&r, [f[3], f[4], f[5]]));
                let ways = self.ways(i, at, &r);
                let stiff: [M6; 2] = std::array::from_fn(|j| std::array::from_fn(|a| std::array::from_fn(|b| (1.0 + ahead) * (0..6).map(|c| k[a][c] * ways[j][c][b]).sum::<f64>())));
                for j in 0..2 {
                    let s = if j == 0 { 1.0 } else { -1.0 };
                    let t = add(twist, cross(sub(at, self.x[i + j]), push));
                    for a in 0..3 { rhs[i + j][a][0] += s * push[a]; rhs[i + j][a + 3][0] += s * t[a]; }
                    for a in 0..6 { for b in 0..6 { diag[i + j][a][b] += (0..6).map(|c| ways[j][c][a] * stiff[j][c][b]).sum::<f64>(); } }
                }
                for a in 0..6 { for b in 0..6 { low[i + 1][a][b] = (0..6).map(|c| ways[1][c][a] * stiff[0][c][b]).sum(); } }
            }
            if let Some((v, to)) = grab { if let Some(&(j, s, _, _)) = self.made.verts.get(v) {
                let j = j as usize;
                let at = p3(self.vertex(v));
                let d = sub(p3(to), at);
                let d = mul(d, 0.08 / dot(d, d).sqrt().max(0.08));
                let share = [1.0 - s, s];
                let ways: [[[f64; 6]; 3]; 2] = std::array::from_fn(|k| {
                    let arm = sub(at, self.x[j + k]);
                    let mut w = [[0.0; 6]; 3];
                    for c in 0..3 { let mut u = [0.0; 3]; u[c] = 1.0; let t = cross(u, arm); for a in 0..3 { w[a][c] = share[k] * u[a]; w[a][c + 3] = share[k] * t[a]; } }
                    w
                });
                const PULL: f64 = 250.0;
                for k in 0..2 { for a in 0..6 {
                    rhs[j + k][a][0] += PULL * (0..3).map(|c| ways[k][c][a] * d[c]).sum::<f64>();
                    for b in 0..6 { diag[j + k][a][b] += PULL * (0..3).map(|c| ways[k][c][a] * ways[k][c][b]).sum::<f64>(); }
                } }
                for a in 0..6 { for b in 0..6 { low[j + 1][a][b] += PULL * (0..3).map(|c| ways[1][c][a] * ways[0][c][b]).sum::<f64>(); } }
            } }
            for i in 0..n { if held[i] {
                diag[i] = std::array::from_fn(|a| std::array::from_fn(|b| if a == b { 1.0 } else { 0.0 }));
                rhs[i] = [[0.0]; 6];
                low[i] = [[0.0; 6]; 6];
                if i + 1 < n { low[i + 1] = [[0.0; 6]; 6]; }
            } }
            let blocks = Blocks::new(&diag, &low);
            blocks.solve(&mut rhs);
            self.part_walls(&blocks, &held, &mut rhs);
            for i in 0..n { if !held[i] {
                let (d, t) = ([rhs[i][0][0], rhs[i][1][0], rhs[i][2][0]], [rhs[i][3][0], rhs[i][4][0], rhs[i][5][0]]);
                self.x[i] = add(self.x[i], d);
                self.q[i] = unit(times(turn(mul(t, 0.5 / dot(t, t).sqrt().max(0.5))), self.q[i]));
            } }
        }
        for i in 0..n {
            self.v[i] = mul(sub(self.x[i], was_x[i]), 1.0 / h);
            self.spin[i] = mul(angle(times(self.q[i], back(was_q[i]))), 1.0 / h);
        }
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
        let own: Vec<M3> = self.q.iter().map(|q| rows(*q)).collect();
        let mids: Vec<M3> = (1..self.q.len()).map(|i| rows(half(self.q[i - 1], self.q[i]))).collect();
        out.extend(self.made.verts.iter().map(|(j, s, p, d)| {
            let j = *j as usize;
            let mut to = [0.0; 3];
            for (i, w) in [(j, 1.0 - s), (j + 1, *s)] { to = add(to, mul(add(self.x[i], on(&own[i], sub(*p, self.made.mid[i]))), w)); }
            let bulge: P3 = std::array::from_fn(|a| (0..6).map(|l| d[a][l] * self.load[j][l]).sum());
            v3f(add(to, on(&mids[j], bulge)))
        }));
    }
}
