//! A stiff part's own mesh, asked how far a point is from it: exact to the triangle where things
//! touch, holes and sharp edges included.
use crate::math::*;
use crate::Mesh;
use std::collections::HashMap;

/// A closed mesh and a grid of cells that know which of its triangles can be the nearest.
#[derive(Clone, Debug)]
pub struct Solid {
    tris: Vec<[V3; 3]>,
    /// Ways out: of the face, its three edges and its three corners.
    out: Vec<[V3; 7]>,
    low: V3, step: f32, n: [usize; 3],
    /// Each cell's triangles: first and count in `list`, which has how far each is from the cell's middle, the nearest first.
    cells: Vec<(u32, u32)>, list: Vec<(f32, u32)>,
    /// How far the part reaches from its origin.
    pub reach: f32,
}
/// The nearest point of a triangle and what it lies on: 0 the face, 1 to 3 an edge, 4 to 6 a corner.
pub(crate) fn nearest(p: V3, t: &[V3; 3]) -> (V3, usize) {
    let [a, b, c] = *t;
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 { return (a, 4); }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 { return (b, 5); }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 { return (a + ab * (d1 / (d1 - d3)), 1); }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 { return (c, 6); }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 { return (a + ac * (d2 / (d2 - d6)), 3); }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 { return (b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))), 2); }
    let s = 1.0 / (va + vb + vc);
    (a + ab * (vb * s) + ac * (vc * s), 0)
}

impl Solid {
    pub fn new(mesh: &Mesh) -> Solid {
        // corners that share a place are one: a display mesh splits them at sharp edges
        let mut name: HashMap<[i32; 3], u32> = HashMap::new();
        let id: Vec<u32> = mesh.verts.iter().map(|v| { let n = name.len() as u32; *name.entry([v.x, v.y, v.z].map(|a| (a * 1e6).round() as i32)).or_insert(n) }).collect();
        let (mut tris, mut ids, mut faces) = (vec![], vec![], vec![]);
        for t in &mesh.tris {
            let p = t.map(|i| mesh.verts[i as usize]);
            let q = t.map(|i| id[i as usize]);
            let n = (p[1] - p[0]).cross(p[2] - p[0]);
            if q[0] == q[1] || q[1] == q[2] || q[2] == q[0] || n.len2() < 1e-24 { continue; }
            tris.push(p); ids.push(q); faces.push(n.unit());
        }
        let mut edges: HashMap<(u32, u32), V3> = HashMap::new();
        let mut corners = vec![V3::ZERO; name.len()];
        for ((p, q), n) in tris.iter().zip(&ids).zip(&faces) { for k in 0..3 {
            let (a, b, c) = (k, (k + 1) % 3, (k + 2) % 3);
            *edges.entry((q[a].min(q[b]), q[a].max(q[b]))).or_insert(V3::ZERO) += *n;
            // a corner's way out leans on each face by its angle there
            corners[q[a] as usize] += *n * (p[b] - p[a]).unit().dot((p[c] - p[a]).unit()).clamp(-1.0, 1.0).acos();
        } }
        let out = ids.iter().zip(&faces).map(|(q, n)| {
            let e = |a: usize, b: usize| edges[&(q[a].min(q[b]), q[a].max(q[b]))].unit();
            [*n, e(0, 1), e(1, 2), e(2, 0), corners[q[0] as usize].unit(), corners[q[1] as usize].unit(), corners[q[2] as usize].unit()]
        }).collect();
        let (lo, hi) = mesh.bounds();
        let size = hi - lo;
        let step = (size.x.max(size.y).max(size.z) / 40.0).max(0.0005);
        let low = lo - v3(step, step, step) * 2.0;
        let n = [size.x, size.y, size.z].map(|s| (s / step).ceil() as usize + 4);
        let mut me = Solid { reach: mesh.verts.iter().map(|v| v.len()).fold(0.0, f32::max), tris, out, low, step, n, cells: vec![], list: vec![] };
        me.sort();
        me
    }
    fn middle(&self, c: usize) -> V3 { let [x, y, _] = self.n; self.low + v3((c % x) as f32 + 0.5, (c / x % y) as f32 + 0.5, (c / x / y) as f32 + 0.5) * self.step }
    fn sort(&mut self) {
        let [nx, ny, nz] = self.n;
        let count = nx * ny * nz;
        let mut near: Vec<Vec<(f32, u32)>> = vec![vec![]; count];
        let reach = self.step * 2.0;
        for (i, t) in self.tris.iter().enumerate() {
            let span = |f: fn(V3) -> f32, low: f32, n: usize| {
                let (a, b) = (f(t[0]).min(f(t[1])).min(f(t[2])), f(t[0]).max(f(t[1])).max(f(t[2])));
                (((a - reach - low) / self.step).floor().max(0.0) as usize, (((b + reach - low) / self.step).ceil() as usize).min(n - 1))
            };
            let (x, y, z) = (span(|p| p.x, self.low.x, nx), span(|p| p.y, self.low.y, ny), span(|p| p.z, self.low.z, nz));
            let face = self.out[i][0];
            for k in z.0..=z.1 { for j in y.0..=y.1 { for l in x.0..=x.1 {
                let c = l + nx * (j + ny * k);
                let p = self.middle(c);
                if (p - t[0]).dot(face).abs() > reach { continue; }
                let d = (p - nearest(p, t).0).len();
                if d < reach { near[c].push((d, i as u32)); }
            } } }
        }
        // the cells further off take over the nearest triangle of a neighbour, ring by ring
        let mut edge: Vec<usize> = (0..count).filter(|c| !near[*c].is_empty()).collect();
        while !edge.is_empty() {
            let mut next: HashMap<usize, (f32, u32)> = HashMap::new();
            for &c in &edge {
                let Some(&(_, t)) = near[c].iter().min_by(|a, b| a.0.total_cmp(&b.0)) else { continue };
                let (x, y, z) = (c % nx, c / nx % ny, c / nx / ny);
                for (o, there) in [(c.wrapping_sub(1), x > 0), (c + 1, x + 1 < nx), (c.wrapping_sub(nx), y > 0), (c + nx, y + 1 < ny), (c.wrapping_sub(nx * ny), z > 0), (c + nx * ny, z + 1 < nz)] {
                    if !there || !near[o].is_empty() { continue; }
                    let p = self.middle(o);
                    let d = (p - nearest(p, &self.tris[t as usize]).0).len();
                    next.entry(o).and_modify(|b| if d < b.0 { *b = (d, t) }).or_insert((d, t));
                }
            }
            edge = next.keys().copied().collect();
            // in order, or two triangles as near as each other would be chosen by chance
            edge.sort_unstable();
            for (c, b) in next { near[c].push(b); }
        }
        for some in &mut near {
            some.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            // any point of the cell is within half its diagonal of its middle
            let best = some.first().map_or(0.0, |s| s.0) + 1.74 * self.step;
            let from = self.list.len() as u32;
            self.list.extend(some.iter().filter(|s| s.0 <= best));
            self.cells.push((from, self.list.len() as u32 - from));
        }
    }
    /// How far `p` is from the surface, below 0 inside, and the way out.
    pub fn distance(&self, p: V3) -> (f32, V3) {
        let r = (p - self.low) * (1.0 / self.step);
        let at = |v: f32, n: usize| (v.max(0.0) as usize).min(n - 1);
        let c = at(r.x, self.n[0]) + self.n[0] * (at(r.y, self.n[1]) + self.n[1] * at(r.z, self.n[2]));
        let ((from, count), off) = (self.cells[c], (p - self.middle(c)).len() * 1.0001);
        let mut best = (f32::INFINITY, V3::ZERO, V3::Z);
        for &(far, t) in &self.list[from as usize..(from + count) as usize] {
            // no triangle from here on can be nearer
            if far > off && (far - off) * (far - off) > best.0 { break; }
            let (q, on) = nearest(p, &self.tris[t as usize]);
            let d = (p - q).len2();
            if d < best.0 { best = (d, q, self.out[t as usize][on]); }
        }
        let (d, q, out) = best;
        if !d.is_finite() { return (f32::MAX, V3::Z); }
        let d = d.sqrt();
        if d < 1e-7 { return (0.0, out); }
        let way = (p - q) * (1.0 / d);
        if way.dot(out) >= 0.0 { (d, way) } else { (-d, -way) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    /// Points all round a part: how far off the nearest triangle of all is, and on which side.
    #[test]
    fn distance_is_the_nearest_triangle_of_all() {
        let ball = Mesh::rounded(V3::ZERO, 0.02, 24);
        let cup = Mesh::lathe(&[[0.0, 0.0], [0.02, 0.0], [0.02, 0.03], [0.015, 0.03], [0.015, 0.004], [0.0, 0.004]], 40);
        let spool = Mesh::lathe(&[[0.0, 0.0], [0.03, 0.0], [0.03, 0.005], [0.01, 0.012], [0.01, 0.02], [0.03, 0.027], [0.03, 0.032], [0.0, 0.032]], 40);
        let block = Mesh::rounded(v3(0.019, 0.017, 0.022), 0.004, 24);
        for (name, mesh) in [("block", block), ("ball", ball), ("cup", cup), ("spool", spool)] {
            let s = Solid::new(&mesh);
            let (lo, hi) = mesh.bounds();
            let (mut worst, mut wrong, mut n) = (0.0f32, 0, 0);
            for i in 0..4000 {
                let f = |k: f32| (i as f32 * k).fract();
                let p = lo + (hi - lo).scale(v3(f(0.6180340) * 1.1 - 0.05, f(0.7548777) * 1.1 - 0.05, f(0.5698403) * 1.1 - 0.05));
                let all = s.tris.iter().map(|t| (p - nearest(p, t).0).len()).fold(f32::INFINITY, f32::min);
                let (d, _) = s.distance(p);
                if all > s.step { continue; }
                n += 1;
                worst = worst.max((d.abs() - all).abs());
                let inside = mesh.crossings(p.x, p.y).iter().take_while(|h| h.0 < p.z).map(|h| h.1).sum::<i32>() != 0;
                if inside != (d < 0.0) && all > 1e-5 { wrong += 1; }
            }
            println!("{name}: {n} points near the surface, off by {:.5} mm at worst, {wrong} on the wrong side", worst * 1e3);
            assert!(n > 300 && worst < 1e-6 && wrong == 0);
        }
    }
}
