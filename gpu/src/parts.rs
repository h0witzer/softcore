//! The hard parts that soft ones touch: a part's surface, laid out so that the card finds its nearest place quickly.
use crate::P;
use std::collections::HashMap;

/// A part's surface in its own place, and how it rubs (0 to 1). Without triangles it only holds things. `wide` for a floor or a
/// wall whose edges are out of reach, so that nothing ever hangs over them.
#[derive(Clone, Debug, Default)]
pub struct Part { pub verts: Vec<P>, pub tris: Vec<[u32; 3]>, pub rub: f32, pub wide: bool }

impl Part {
    /// How many points its sharp edges get, for a cloth with points `size` apart.
    pub fn sharp_points(&self, size: f32, near: f32) -> usize { self.sharp(size, near).len() }
    /// Points along its edges and tight bends, on which a cloth with points `size` apart would otherwise hang through by
    /// more than half of `near`.
    pub(crate) fn sharp(&self, size: f32, near: f32) -> Vec<P> {
        if self.wide { return vec![]; }
        let mut seen = HashMap::new(); let id: Vec<u32> = self.verts.iter().map(|v| { let n = seen.len() as u32; *seen.entry(v.map(|x| (x * 1e6).round() as i64)).or_insert(n) }).collect();
        let mut edge = HashMap::<[u32; 2], Vec<(usize, P, P)>>::new();
        for (t, f) in self.tris.iter().enumerate() { for c in 0..3 { let (a, b) = (f[c], f[(c + 1) % 3]); let (i, j) = (id[a as usize], id[b as usize]); if i != j { let (p, q) = (self.verts[a as usize], self.verts[b as usize]); edge.entry([i.min(j), i.max(j)]).or_default().push(if i < j { (t, p, q) } else { (t, q, p) }); } } }
        let tri = |t: usize| self.tris[t].map(|i| self.verts[i as usize]); let normal = |t: usize| { let q = tri(t); unit(cross(sub(q[1], q[0]), sub(q[2], q[0]))) }; let mid = |t: usize| { let q = tri(t); mul(add(q[0], add(q[1], q[2])), 1.0 / 3.0) };
        let mut taken = std::collections::HashSet::new(); let mut out = vec![]; let gap = 0.6 * size; let mut edges: Vec<_> = edge.into_iter().collect(); edges.sort_by_key(|e| e.0);
        for (_, e) in edges {
            let (p, q) = (e[0].1, e[0].2); let long = dot(sub(q, p), sub(q, p)).sqrt(); if long < 1e-9 { continue; }
            if e.len() == 2 {
                let (n, m) = (normal(e[0].0), normal(e[1].0)); if dot(n, sub(mid(e[1].0), p)) >= -1e-9 { continue; }     // flat or hollow
                let angle = dot(n, m).clamp(-1.0, 1.0).acos(); let along = mul(sub(q, p), 1.0 / long); let off = |t: usize| { let d = sub(mid(t), p); let d = sub(d, mul(along, dot(d, along))); 1.5 * dot(d, d).sqrt() };
                let wide = 0.5 * (off(e[0].0) + off(e[1].0)); let turns = angle * (size / wide.max(1e-9)).max(1.0).min(3.0 / angle.max(1e-6)); if turns * size < 4.0 * near { continue; }
            }
            let k = (long / gap).ceil().max(1.0) as usize; for i in 0..=k { let x = add(p, mul(sub(q, p), i as f32 / k as f32)); if taken.insert(x.map(|v| (v / gap * 1.4).round() as i32)) { out.push(x); } }
        }
        out
    }
}

fn sub(a: P, b: P) -> P { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
pub(crate) fn add(a: P, b: P) -> P { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
fn mul(a: P, k: f32) -> P { a.map(|x| x * k) }
fn cross(a: P, b: P) -> P { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }
fn dot(a: P, b: P) -> f32 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
pub(crate) fn turn(q: [f32; 4], a: P) -> P { let v = [q[0], q[1], q[2]]; add(a, mul(cross(v, add(cross(v, a), mul(a, q[3]))), 2.0)) }
fn unit(a: P) -> P { let l = dot(a, a).sqrt(); if l > 1e-20 { mul(a, 1.0 / l) } else { a } }
fn w(a: P, k: f32) -> [f32; 4] { [a[0], a[1], a[2], k] }

/// A box around some triangles: its corners, where to go on when it is too far, and its own few triangles.
struct Node { lo: P, hi: P, skip: u32, leaf: u32 }

/// For every part a line that says where its boxes are; then all boxes; then all triangles, each with the way out over its
/// face, its corners and its edges.
pub(crate) fn lay(parts: &[Part], m: &mut Vec<[f32; 4]>, m_node: &mut u32, m_skin: &mut u32) {
    let (mut nodes, mut skin): (Vec<Node>, Vec<[f32; 4]>) = (vec![], vec![]);
    for p in parts {
        let first = nodes.len();
        if !p.tris.is_empty() {
            // corners at one place are one corner
            let mut seen = HashMap::new(); let id: Vec<u32> = p.verts.iter().map(|v| { let n = seen.len() as u32; *seen.entry(v.map(|x| (x * 1e6).round() as i64)).or_insert(n) }).collect();
            let (mut corner, mut edge) = (vec![[0.0f32; 3]; seen.len()], HashMap::<[u32; 2], P>::new());
            let tri = |t: usize| p.tris[t].map(|i| p.verts[i as usize]); let normal = |t: usize| { let q = tri(t); unit(cross(sub(q[1], q[0]), sub(q[2], q[0]))) }; let key = |a: u32, b: u32| { let (a, b) = (id[a as usize], id[b as usize]); [a.min(b), a.max(b)] };
            for t in 0..p.tris.len() {
                let (q, i, n) = (tri(t), p.tris[t], normal(t));
                for c in 0..3 {
                    let (a, b) = (unit(sub(q[(c + 1) % 3], q[c])), unit(sub(q[(c + 2) % 3], q[c]))); let k = id[i[c] as usize] as usize; corner[k] = add(corner[k], mul(n, dot(a, b).clamp(-1.0, 1.0).acos()));
                    let e = edge.entry(key(i[c], i[(c + 1) % 3])).or_default(); *e = add(*e, n);
                }
            }
            let mut order: Vec<usize> = (0..p.tris.len()).filter(|&t| { let q = tri(t); dot(cross(sub(q[1], q[0]), sub(q[2], q[0])), normal(t)) > 0.0 }).collect(); let base = skin.len() / 9;
            build(&mut order, 0, base, &tri, &mut nodes);
            for &t in &order {
                let (q, i, n) = (tri(t), p.tris[t], normal(t)); for c in 0..3 { skin.push(w(q[c], n[c])); } for c in 0..3 { skin.push(w(unit(corner[id[i[c] as usize] as usize]), 0.0)); }
                for c in 0..3 { skin.push(w(unit(edge[&key(i[c], i[(c + 1) % 3])]), 0.0)); }
            }
        }
        m.push([first as f32, nodes.len() as f32, p.rub, 0.0]);
    }
    *m_node = m.len() as u32; for n in &nodes { m.push(w(n.lo, f32::from_bits(n.skip))); m.push(w(n.hi, f32::from_bits(n.leaf))); } *m_skin = m.len() as u32; m.extend(skin);
}
fn build(order: &mut [usize], from: usize, base: usize, tri: &impl Fn(usize) -> [P; 3], nodes: &mut Vec<Node>) {
    let me = nodes.len(); let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]); for &t in order.iter() { for q in tri(t) { for a in 0..3 { lo[a] = lo[a].min(q[a]); hi[a] = hi[a].max(q[a]); } } }
    nodes.push(Node { lo, hi, skip: 0, leaf: u32::MAX });
    if order.len() <= 4 { nodes[me].leaf = (((base + from) as u32) << 3) | order.len() as u32; } else {
        let a = (0..3).max_by(|&a, &b| (hi[a] - lo[a]).total_cmp(&(hi[b] - lo[b]))).unwrap(); let mid = |t: usize| { let q = tri(t); q[0][a] + q[1][a] + q[2][a] }; let half = order.len() / 2; order.select_nth_unstable_by(half, |&x, &y| mid(x).total_cmp(&mid(y)));
        let (l, r) = order.split_at_mut(half); build(l, from, base, tri, nodes); build(r, from + half, base, tri, nodes);
    }
    nodes[me].skip = nodes.len() as u32;
}
