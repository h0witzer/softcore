//! Cuts a flat piece to its outline: points along the outline, points of a square grid inside it, and between them the triangles that
//! are the least flat (constrained Delaunay). Nothing ever goes across the outline, so a slit stays open however narrow it is.
use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};

type P = [f32; 2];
fn far(a: P, b: P) -> f32 { (a[0] - b[0]).hypot(a[1] - b[1]) }

/// The grid that is laid over the piece: where it starts, how many cells and how large they are.
pub struct Grid { pub lo: P, pub n: [usize; 2], pub step: P }

/// `rim`: the sides of the outline and of its holes, with the piece on their left. Gives points and triangles.
pub fn cut(rim: &[(P, P)], grid: &Grid) -> (Vec<P>, Vec<[u32; 3]>) {
    let (step, lo) = (grid.step, grid.lo);
    let size = step[0].min(step[1]);
    let loops: Vec<Vec<P>> = chains(rim).iter().filter_map(|l| spaced(l, size)).collect();
    let rim: Vec<(P, P)> = loops.iter().flat_map(|l| (0..l.len()).map(|i| (l[i], l[(i + 1) % l.len()]))).collect();
    let within = |p: P| rim.iter().filter(|(a, b)| (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1])).count() % 2 == 1;
    let to_rim = |p: P| rim.iter().map(|(a, b)| { let (d, r) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]); let t = ((d[0] * r[0] + d[1] * r[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-20)).clamp(0.0, 1.0); far(p, [a[0] + d[0] * t, a[1] + d[1] * t]) }).fold(f32::MAX, f32::min);
    let whole = |p: P| p.map(|v| (v as f64 * 1e6).round() as i64);
    let mut net = Net::new();
    for j in 0..=grid.n[1] { for i in 0..=grid.n[0] {
        let p = [lo[0] + step[0] * i as f32, lo[1] + step[1] * j as f32];
        if within(p) && to_rim(p) > 0.55 * size { net.add(whole(p)); }
    } }
    for l in &loops {
        let ids: Vec<u32> = l.iter().map(|p| net.add(whole(*p))).collect();
        for i in 0..ids.len() { net.sides.push([ids[i], ids[(i + 1) % ids.len()]]); }
    }
    for [a, b] in std::mem::take(&mut net.sides) { net.keep(a, b); }
    // a whole cell can be halved either way: by turns, like a chessboard
    let mut inner: Vec<[u32; 2]> = net.left.keys().copied().filter(|e| e[0] < e[1] && e[0] > 2 && !net.kept.contains(e)).collect();
    inner.sort();
    for [a, b] in inner {
        let (Some(c), Some(d)) = (net.beyond(a, b), net.beyond(b, a)) else { continue };
        let [p, q, r, s] = [a, b, c, d].map(|i| net.at[i as usize]);
        if (0..2).any(|k| (p[k] + q[k] - r[k] - s[k]).abs() > 4 || ((q[k] - p[k]).abs() - (s[k] - r[k]).abs()).abs() > 4) { continue; }
        let cell = [0, 1].map(|k| ((0.5e-6 * (p[k] + q[k]) as f32 - lo[k]) / step[k]).floor() as i64);
        if ((q[0] - p[0]) * (q[1] - p[1]) > 0) != ((cell[0] + cell[1]) % 2 == 0) { net.flip(a, b); }
    }
    let at: Vec<P> = net.at.iter().map(|p| p.map(|v| (v as f64 * 1e-6) as f32)).collect();
    // beside the outline its direction tells what is fabric, elsewhere the middle of the triangle
    let beside = |t: &[u32; 3], back: usize| (0..3).any(|i| net.own.contains(&[t[(i + back) % 3], t[(i + 1 - back) % 3]]));
    let mut tris: Vec<[u32; 3]> = net.tris.iter().copied().filter(|t| t.iter().all(|i| *i > 2) && if beside(t, 0) { true } else if beside(t, 1) { false } else { within([0, 1].map(|k| t.iter().map(|i| at[*i as usize][k]).sum::<f32>() / 3.0)) }).collect();
    // a needle of a tip ends where there is next to nothing of it: a point that weighs nothing is thrown about by any force
    loop {
        let mut on: HashMap<u32, u32> = HashMap::new();
        for i in tris.iter().flatten() { *on.entry(*i).or_default() += 1; }
        let many = tris.len();
        tris.retain(|t| {
            let p = t.map(|i| at[i as usize]);
            let twice = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[1][1] - p[0][1]) * (p[2][0] - p[0][0]);
            let long = (0..3).map(|k| far(p[k], p[(k + 1) % 3])).fold(0.0, f32::max);
            twice > 0.06 * size * long && (twice > 0.06 * size * size || t.iter().all(|i| on[i] > 1))
        });
        if tris.len() == many { break; }
    }
    // row by row, only what has fabric
    let mut used: Vec<u32> = tris.iter().flatten().copied().collect();
    used.sort(); used.dedup();
    used.sort_by_key(|i| { let p = at[*i as usize]; (((p[1] - lo[1]) / step[1]).round() as i64, net.at[*i as usize][0]) });
    let name: HashMap<u32, u32> = used.iter().enumerate().map(|(k, i)| (*i, k as u32)).collect();
    for i in tris.iter_mut().flatten() { *i = name[i]; }
    tris.sort_by_key(|t| *t.iter().min().unwrap_or(&0));
    (used.iter().map(|i| at[*i as usize]).collect(), tris)
}

/// The sides one after the other, each loop on its own.
fn chains(rim: &[(P, P)]) -> Vec<Vec<P>> {
    let key = |p: P| p.map(|v| (v * 1e6).round() as i64);
    let mut from: BTreeMap<[i64; 2], Vec<(P, P)>> = BTreeMap::new();
    for s in rim { from.entry(key(s.0)).or_default().push(*s); }
    let mut out = vec![];
    while let Some(start) = from.iter().find(|f| !f.1.is_empty()).map(|f| *f.0) {
        let (mut l, mut at) = (vec![], start);
        while let Some((p, q)) = from.get_mut(&at).and_then(|s| s.pop()) { l.push(p); at = key(q); if at == start { break; } }
        out.push(l);
    }
    out
}

/// The same loop with points as far apart as those of the grid. Its corners stay; of two that are nearer to each other than a quarter
/// of a cell only the sharper one does. A hole smaller than a cell closes.
fn spaced(l: &[P], size: f32) -> Option<Vec<P>> {
    let n = l.len();
    if n < 3 { return None; }
    let mut on = vec![0.0f32];
    for i in 0..n { on.push(on[i] + far(l[i], l[(i + 1) % n])); }
    let all = on[n];
    if (0..n).map(|i| { let (a, b) = (l[i], l[(i + 1) % n]); a[0] * b[1] - a[1] * b[0] }).sum::<f32>() < 0.0 && all < 4.0 * size { return None; }
    // how far the outline turns at each point
    let turn: Vec<f32> = (0..n).map(|i| { let (a, b, c) = (l[(i + n - 1) % n], l[i], l[(i + 1) % n]); let (u, v) = ([b[0] - a[0], b[1] - a[1]], [c[0] - b[0], c[1] - b[1]]); (u[0] * v[1] - u[1] * v[0]).atan2(u[0] * v[0] + u[1] * v[1]).abs() }).collect();
    let mut corners: Vec<usize> = (0..n).filter(|i| turn[*i] > 0.35).collect();
    let way = |a: usize, b: usize| (on[b] - on[a]).rem_euclid(all);
    while corners.len() > 3 {
        let m = corners.len();
        let Some(k) = (0..m).filter(|k| way(corners[*k], corners[(*k + 1) % m]) < 0.25 * size).min_by(|a, b| way(corners[*a], corners[(*a + 1) % m]).total_cmp(&way(corners[*b], corners[(*b + 1) % m]))) else { break };
        let other = (k + 1) % m;
        corners.remove(if turn[corners[k]] < turn[corners[other]] { k } else { other });
    }
    let round = corners.is_empty();
    if round { corners.push(0); }
    let along = |s: f32| { let s = s.rem_euclid(all); let i = on.partition_point(|v| *v <= s).clamp(1, n) - 1; let t = ((s - on[i]) / (on[i + 1] - on[i]).max(1e-12)).clamp(0.0, 1.0); let (a, b) = (l[i], l[(i + 1) % n]); [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t] };
    let mut out = vec![];
    for (k, &a) in corners.iter().enumerate() {
        let b = corners[(k + 1) % corners.len()];
        let long = if a == b { all } else { way(a, b) };
        let bends: f32 = (0..n).filter(|i| *i != a && *i != b && way(a, *i) < long).map(|i| turn[i]).sum();
        let count = (long / size).round().max((bends / 0.7).ceil().min((long / (0.35 * size)).floor())).max(if round { 6.0 } else if corners.len() == 1 { 4.0 } else if corners.len() == 2 { 2.0 } else { 1.0 }) as usize;
        out.push(l[a]);
        for i in 1..count { out.push(along(on[a] + long * i as f32 / count as f32)); }
    }
    Some(out)
}

/// Points in whole micrometres, so that which side of a line one is on is never in doubt, and the triangles between them.
struct Net { at: Vec<[i64; 2]>, tris: Vec<[u32; 3]>, left: HashMap<[u32; 2], u32>, kept: HashSet<[u32; 2]>, own: HashSet<[u32; 2]>, sides: Vec<[u32; 2]>, last: u32 }
/// Positive where `c` is left of the line from `a` to `b`.
fn turn(a: [i64; 2], b: [i64; 2], c: [i64; 2]) -> i128 { (b[0] - a[0]) as i128 * (c[1] - a[1]) as i128 - (b[1] - a[1]) as i128 * (c[0] - a[0]) as i128 }
impl Net {
    /// One triangle a hundred metres wide around everything.
    fn new() -> Net {
        const R: i64 = 100_000_000;
        let mut net = Net { at: vec![[-R, -R], [R, -R], [0, R]], tris: vec![], left: HashMap::new(), kept: HashSet::new(), own: HashSet::new(), sides: vec![], last: 0 };
        net.tris.push([0; 3]); net.put(0, [0, 1, 2]);
        net
    }
    fn put(&mut self, k: u32, t: [u32; 3]) {
        if k as usize == self.tris.len() { self.tris.push(t); } else { self.tris[k as usize] = t; }
        for i in 0..3 { self.left.insert([t[i], t[(i + 1) % 3]], k); }
        self.last = k;
    }
    /// The third point of the triangle left of a side.
    fn beyond(&self, a: u32, b: u32) -> Option<u32> { self.left.get(&[a, b]).and_then(|k| self.tris[*k as usize].iter().copied().find(|i| *i != a && *i != b)) }
    fn turn(&self, a: u32, b: u32, c: u32) -> i128 { turn(self.at[a as usize], self.at[b as usize], self.at[c as usize]) }
    /// The two triangles on a side share the other diagonal instead.
    fn flip(&mut self, a: u32, b: u32) -> Option<[u32; 2]> {
        let (c, d) = (self.beyond(a, b)?, self.beyond(b, a)?);
        let (k, j) = (self.left.remove(&[a, b])?, self.left.remove(&[b, a])?);
        self.put(k, [c, a, d]); self.put(j, [d, b, c]);
        Some([c, d])
    }
    fn settle(&mut self, mut todo: Vec<[u32; 2]>) {
        while let Some([a, b]) = todo.pop() {
            if self.kept.contains(&[a, b]) { continue; }
            let (Some(c), Some(d)) = (self.beyond(a, b), self.beyond(b, a)) else { continue };
            // is the one beyond in the circle through the other three?
            let o = self.at[d as usize];
            let [p, q, r] = [a, b, c].map(|i| { let v = self.at[i as usize]; [(v[0] - o[0]) as i128, (v[1] - o[1]) as i128] });
            let s = |v: [i128; 2]| v[0] * v[0] + v[1] * v[1]; let x = |u: [i128; 2], v: [i128; 2]| u[0] * v[1] - u[1] * v[0];
            if s(p) * x(q, r) + s(q) * x(r, p) + s(r) * x(p, q) > 0 { self.flip(a, b); todo.extend([[a, d], [d, b], [b, c], [c, a]]); }
        }
    }
    fn add(&mut self, p: [i64; 2]) -> u32 {
        let mut k = self.last;
        let t = 'walk: loop {
            let t = self.tris[k as usize];
            for i in 0..3 { let (a, b) = (t[i], t[(i + 1) % 3]); if turn(self.at[a as usize], self.at[b as usize], p) < 0 { if let Some(j) = self.left.get(&[b, a]) { k = *j; continue 'walk; } } }
            break t;
        };
        if let Some(same) = t.iter().find(|i| self.at[**i as usize] == p) { return *same; }
        let n = self.at.len() as u32;
        self.at.push(p);
        let more = self.tris.len() as u32;
        let on = (0..3).find(|i| self.turn(t[*i], t[(*i + 1) % 3], n) == 0);
        if let Some((a, b, c, d, j)) = on.and_then(|i| { let (a, b, c) = (t[i], t[(i + 1) % 3], t[(i + 2) % 3]); Some((a, b, c, self.beyond(b, a)?, *self.left.get(&[b, a])?)) }) {
            self.left.remove(&[a, b]); self.left.remove(&[b, a]);
            self.put(k, [a, n, c]); self.put(more, [n, b, c]); self.put(j, [b, n, d]); self.put(more + 1, [n, a, d]);
            self.settle(vec![[c, a], [b, c], [d, b], [a, d]]);
        } else {
            let [a, b, c] = t;
            self.put(k, [a, b, n]); self.put(more, [b, c, n]); self.put(more + 1, [c, a, n]);
            self.settle(vec![[a, b], [b, c], [c, a]]);
        }
        n
    }
    /// Whether the sides ab and cd go across each other.
    fn across(&self, a: u32, b: u32, c: u32, d: u32) -> bool { self.turn(a, b, c).signum() * self.turn(a, b, d).signum() < 0 && self.turn(c, d, a).signum() * self.turn(c, d, b).signum() < 0 }
    /// Makes a side of the outline a side of triangles, and lets nothing go across it from then on.
    fn keep(&mut self, a: u32, b: u32) {
        if a == b { return; }
        if !self.left.contains_key(&[a, b]) {
            // a point right on it divides it
            let [p, q] = [a, b].map(|i| self.at[i as usize]);
            let between = |v: [i64; 2]| (0..2).all(|k| v[k] >= p[k].min(q[k]) && v[k] <= p[k].max(q[k]));
            if let Some(i) = (3..self.at.len() as u32).find(|i| *i != a && *i != b && between(self.at[*i as usize]) && self.turn(a, b, *i) == 0) { self.keep(a, i); return self.keep(i, b); }
            let mut over: Vec<[u32; 2]> = self.left.keys().copied().filter(|e| e[0] < e[1] && self.across(a, b, e[0], e[1])).collect();
            over.sort();
            let (mut over, mut fresh, mut tries) = (VecDeque::from(over), vec![], 0);
            while let Some([u, v]) = over.pop_front() {
                tries += 1;
                // an outline that crosses itself stays as it is there
                if tries > 20_000 || self.kept.contains(&[u, v]) { return; }
                let (Some(c), Some(d)) = (self.beyond(u, v), self.beyond(v, u)) else { return };
                if !self.across(u, v, c, d) { over.push_back([u, v]); continue; }
                self.flip(u, v);
                if self.across(a, b, c, d) { over.push_back([c, d]); } else { fresh.push([c, d]); }
            }
            self.kept.extend([[a, b], [b, a]]); self.own.insert([a, b]);
            return self.settle(fresh);
        }
        self.kept.extend([[a, b], [b, a]]); self.own.insert([a, b]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn of(l: &[P], cells: usize) -> (Vec<P>, Vec<[u32; 3]>, f32) {
        let rim: Vec<(P, P)> = (0..l.len()).map(|i| (l[i], l[(i + 1) % l.len()])).collect();
        let (points, tris) = cut(&rim, &Grid { lo: [0.0; 2], n: [cells; 2], step: [0.3 / cells as f32; 2] });
        let area = tris.iter().map(|t| { let [a, b, c] = t.map(|i| points[i as usize]); let twice = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]); assert!(twice > 0.0); 0.5 * twice }).sum();
        (points, tris, area)
    }
    #[test]
    fn a_square_is_a_chessboard() {
        let (points, tris, area) = of(&[[0.0, 0.0], [0.3, 0.0], [0.3, 0.3], [0.0, 0.3]], 10);
        assert_eq!((points.len(), tris.len()), (121, 200));
        assert!((area - 0.09).abs() < 1e-6);
        // the longest side of every triangle halves a cell, up or down by turns
        for t in &tris {
            let p = t.map(|i| points[i as usize]);
            let (a, b) = (0..3).map(|k| (p[k], p[(k + 1) % 3])).max_by(|a, b| far(a.0, a.1).total_cmp(&far(b.0, b.1))).unwrap();
            assert!((far(a, b) - 0.03 * 2f32.sqrt()).abs() < 1e-5);
            let cell = [0, 1].map(|k| (0.5 * (a[k] + b[k]) / 0.03).floor() as i32);
            assert_eq!((b[0] - a[0]) * (b[1] - a[1]) > 0.0, (cell[0] + cell[1]) % 2 == 0);
        }
    }
    #[test]
    fn a_slit_of_half_a_millimetre_stays_open() {
        for cells in [6, 10, 23, 60] {
            let (points, tris, area) = of(&[[0.0, 0.0], [0.14975, 0.0], [0.14975, 0.2], [0.15025, 0.2], [0.15025, 0.0], [0.3, 0.0], [0.3, 0.3], [0.0, 0.3]], cells);
            // its end is narrower than a quarter of a cell, so the slit runs to a point
            assert!((area - 0.0899).abs() < 2e-5, "{area}");
            for t in &tris { let p = t.map(|i| points[i as usize]); for k in 0..3 { let (a, b) = (p[k], p[(k + 1) % 3]); assert!((a[0] - 0.15) * (b[0] - 0.15) > 0.0 || a[1].max(b[1]) >= 0.1999, "{a:?} {b:?}"); } }
        }
    }
}
