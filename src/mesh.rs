//! Triangle meshes: simple shapes, refining to a largest edge, and the inside test the rubber
//! lattice is filled by. Vertices are split at sharp edges, as a CAD display mesh has them.
use crate::math::*;
use std::collections::HashMap;

#[derive(Clone, Debug, Default)]
pub struct Mesh { pub verts: Vec<V3>, pub tris: Vec<[u32; 3]> }

impl Mesh {
    pub fn add(&mut self, o: &Mesh) {
        let n = self.verts.len() as u32;
        self.verts.extend(&o.verts);
        self.tris.extend(o.tris.iter().map(|t| t.map(|i| i + n)));
    }
    pub fn moved(mut self, q: Quat, by: V3) -> Mesh { for v in &mut self.verts { *v = q.rot(*v) + by; } self }
    fn quad(&mut self, p: [V3; 4]) {
        let n = self.verts.len() as u32;
        self.verts.extend(p);
        self.tris.extend([[n, n + 1, n + 2], [n, n + 2, n + 3]]);
    }
    /// The four-sided profile `p` (counterclockwise in XZ seen from -Y), from y0 to y1.
    pub fn prism(p: [[f32; 2]; 4], y0: f32, y1: f32) -> Mesh {
        let mut m = Mesh::default();
        let at = |i: usize, y: f32| v3(p[i][0], y, p[i][1]);
        m.quad([at(0, y0), at(1, y0), at(2, y0), at(3, y0)]);
        m.quad([at(3, y1), at(2, y1), at(1, y1), at(0, y1)]);
        for i in 0..4 { let j = (i + 1) % 4; m.quad([at(j, y0), at(i, y0), at(i, y1), at(j, y1)]); }
        m
    }
    pub fn cuboid(half: V3) -> Mesh { Mesh::prism([[-half.x, -half.z], [half.x, -half.z], [half.x, half.z], [-half.x, half.z]], -half.y, half.y) }
    /// A flat piece from its outline, which may go in and out but not cross itself; it faces the side from which the outline runs
    /// against the clock.
    pub fn sheet(ring: &[V3]) -> Mesh {
        let up = (0..ring.len()).fold(V3::ZERO, |n, i| n + ring[i].cross(ring[(i + 1) % ring.len()]));
        let turn = |a: u32, b: u32, c: u32| (ring[b as usize] - ring[a as usize]).cross(ring[c as usize] - ring[a as usize]).dot(up);
        let (mut left, mut tris): (Vec<u32>, _) = ((0..ring.len() as u32).collect(), vec![]);
        while left.len() > 2 {
            // the corner that sticks out the most sharply filled with nothing in it goes first
            let n = left.len();
            let ear = (0..n).filter(|&i| {
                let [a, b, c] = [left[(i + n - 1) % n], left[i], left[(i + 1) % n]];
                turn(a, b, c) > 0.0 && !left.iter().any(|&p| p != a && p != b && p != c && turn(a, b, p) >= 0.0 && turn(b, c, p) >= 0.0 && turn(c, a, p) >= 0.0)
            }).max_by(|&i, &j| { let fat = |i: usize| { let [a, b, c] = [left[(i + n - 1) % n], left[i], left[(i + 1) % n]].map(|k| ring[k as usize]); (b - a).unit().cross((c - b).unit()).len() }; fat(i).total_cmp(&fat(j)) });
            let i = ear.unwrap_or(0);
            if ear.is_some() { tris.push([left[(i + n - 1) % n], left[i], left[(i + 1) % n]]); }
            left.remove(i);
        }
        Mesh { verts: ring.to_vec(), tris }
    }
    /// A profile of (radius, z) points turned about Z, its corners sharp.
    pub fn lathe(profile: &[[f32; 2]], sides: usize) -> Mesh {
        let mut m = Mesh::default();
        for s in profile.windows(2) {
            let n = m.verts.len() as u32;
            for i in 0..=sides {
                let (sn, cs) = (std::f32::consts::TAU * i as f32 / sides as f32).sin_cos();
                m.verts.extend(s.iter().map(|&[r, z]| v3(r * cs, r * sn, z)));
            }
            for i in 0..sides as u32 { let a = n + 2 * i; m.tris.extend([[a, a + 2, a + 3], [a, a + 3, a + 1]]); }
        }
        m.tris.retain(|t| (m.verts[t[1] as usize] - m.verts[t[0] as usize]).cross(m.verts[t[2] as usize] - m.verts[t[0] as usize]).len2() > 1e-20);
        m
    }
    /// The closed profile `ring` of (radius, z) points turned about Z, smooth all over but where
    /// a point is given twice.
    pub fn turned(ring: &[[f32; 2]], sides: usize) -> Mesh {
        let mut m = Mesh::default();
        for i in 0..sides { let (s, c) = (std::f32::consts::TAU * i as f32 / sides as f32).sin_cos(); m.verts.extend(ring.iter().map(|&[r, z]| v3(r * c, r * s, z))); }
        let n = ring.len();
        for i in 0..sides { for k in 0..n {
            let l = (k + 1) % n;
            if ring[k] == ring[l] { continue; }
            let at = |i: usize, k: usize| (i % sides * n + k) as u32;
            m.tris.extend([[at(i, k), at(i + 1, k), at(i + 1, l)], [at(i, k), at(i + 1, l), at(i, l)]]);
        } }
        m
    }
    /// A round wire of radius `r` along `path`, its ends closed.
    pub fn wire(path: &[V3], r: f32, sides: usize) -> Mesh {
        let mut m = Mesh::default();
        // a flat-sided wire with the round one's area, so that it is as stiff
        let step = std::f32::consts::TAU / sides as f32;
        let r = r * (step / step.sin()).sqrt();
        let last = path.len() - 1;
        let way = |i: usize| (path[(i + 1).min(last)] - path[i.saturating_sub(1)]).unit();
        let first = way(0);
        let mut side = first.cross(if first.x.abs() < 0.8 { V3::X } else { V3::Y }).unit();
        for i in 0..=last {
            // the ring is carried along the path without turning about it
            side = Quat::between(way(i.saturating_sub(1)), way(i)).rot(side);
            let t = way(i);
            side = (side - t * side.dot(t)).unit();
            let up = t.cross(side);
            for k in 0..sides { let (s, c) = (std::f32::consts::TAU * k as f32 / sides as f32).sin_cos(); m.verts.push(path[i] + (side * c + up * s) * r); }
        }
        let n = sides as u32;
        for i in 0..last as u32 { for k in 0..n { let (a, b) = (i * n + k, i * n + (k + 1) % n); m.tris.extend([[a, b, b + n], [a, b + n, a + n]]); } }
        for (ring, out) in [(0, false), (last as u32 * n, true)] {
            let c = m.verts.len() as u32;
            m.verts.push(path[if out { last } else { 0 }]);
            for k in 0..n { let v = m.verts[(ring + k) as usize]; m.verts.push(v); }
            for k in 0..n { let (a, b) = (c + 1 + k, c + 1 + (k + 1) % n); m.tris.push(if out { [c, a, b] } else { [c, b, a] }); }
        }
        m
    }
    /// A pulling spring along Z, its middle at the origin: `turns` turns of `wire` thick wire on
    /// a circle of radius `r`, `pitch` apart, with a hook at each end. Also gives how far from
    /// the middle the pins sit in the hooks.
    pub fn spring(wire: f32, r: f32, pitch: f32, turns: usize, sides: usize) -> (Mesh, f32) {
        use std::f32::consts::{PI, TAU};
        let (half, loop_r) = (pitch * turns as f32 / 2.0, r * 0.75);
        let top = half + loop_r + 2.4 * wire;
        // from the end of the coil up into a loop over the middle
        let (a, d) = (v3(r, 0.0, half), v3(0.0, loop_r, top));
        let (b, c) = (a + v3(0.0, r * 0.9, pitch * 0.15), d - V3::Z * (loop_r * 0.7));
        let mut hook: Vec<V3> = (1..=10).map(|i| { let t = i as f32 / 10.0; let u = 1.0 - t; a * (u * u * u) + b * (3.0 * u * u * t) + c * (3.0 * u * t * t) + d * (t * t * t) }).collect();
        hook.extend((1..=18).map(|i| { let (s, k) = (1.42 * PI * i as f32 / 18.0).sin_cos(); v3(0.0, loop_r * k, top + loop_r * s) }));
        let mut path: Vec<V3> = hook.iter().rev().map(|p| v3(p.x, -p.y, -p.z)).collect();
        path.extend((0..=turns * 20).map(|i| { let (s, c) = (TAU * i as f32 / 20.0).sin_cos(); v3(r * c, r * s, pitch * i as f32 / 20.0 - half) }));
        path.extend(hook);
        (Mesh::wire(&path, wire / 2.0, sides), top + loop_r - wire / 2.0)
    }
    /// A rubber boot: `folds` folds of parallel walls `deep` long joined by round tips of radius
    /// `tip` (both on the middle of the wall) from radius `r` outwards, a collar at each end.
    #[allow(clippy::too_many_arguments)]
    pub fn bellows(r: f32, tip: f32, deep: f32, folds: usize, wall: f32, collar: f32, sides: usize) -> Mesh {
        use std::f32::consts::PI;
        // points on the middle of the wall, each with the way out of the boot
        let mut line: Vec<([f32; 2], [f32; 2])> = (0..4).map(|i| ([r, collar * i as f32 / 4.0], [1.0, 0.0])).collect();
        let mut arc = |c: [f32; 2], from: f32, to: f32, out: f32| for i in 0..=6 { let (s, k) = (from + (to - from) * i as f32 / 6.0).sin_cos(); line.push(([c[0] + tip * k, c[1] + tip * s], [k * out, s * out])); };
        arc([r + tip, collar], PI, PI / 2.0, -1.0);
        for f in 0..folds {
            let z = collar + (4 * f + 2) as f32 * tip;
            arc([r + tip + deep, z], -PI / 2.0, PI / 2.0, 1.0);
            if f + 1 < folds { arc([r + tip, z + 2.0 * tip], -PI / 2.0, -1.5 * PI, -1.0); }
        }
        let top = collar + (4 * folds) as f32 * tip;
        arc([r + tip, top], -PI / 2.0, -PI, -1.0);
        line.extend((1..=4).map(|i| ([r, top + collar * i as f32 / 4.0], [1.0, 0.0])));
        let side = |s: f32| line.iter().map(move |(p, n)| [p[0] + s * n[0], p[1] + s * n[1]]);
        let mut ring: Vec<[f32; 2]> = side(wall / 2.0).collect();
        ring.push(ring[ring.len() - 1]);
        ring.extend(side(-wall / 2.0).collect::<Vec<_>>().into_iter().rev().take(1));
        ring.extend(side(-wall / 2.0).collect::<Vec<_>>().into_iter().rev());
        ring.push(ring[ring.len() - 1]);
        ring.push(ring[0]);
        Mesh::turned(&ring, sides)
    }
    /// A box of half size `half` rounded by `r`: a ball, a capsule or a plate by its sizes.
    pub fn rounded(half: V3, r: f32, n: usize) -> Mesh {
        let mut m = Mesh::default();
        for i in 0..=n {
            let (sa, ca) = (std::f32::consts::PI * (i as f32 / n as f32 - 0.5)).sin_cos();
            // never below nothing at the poles, where it would swap the corners
            let ca = ca.max(1e-6);
            for j in 0..=2 * n {
                let (sb, cb) = (std::f32::consts::PI * (j as f32 + 0.001) / n as f32).sin_cos();
                let d = v3(ca * cb, ca * sb, sa);
                let side = |a: f32, h: f32| if a >= 0.0 { h } else { -h };
                m.verts.push(d * r + v3(side(d.x, half.x), side(d.y, half.y), side(d.z, half.z)));
            }
        }
        if half.x > 0.0 && half.y > 0.0 {
            // the flat top and bottom, which the rounded part leaves open
            for s in [1.0f32, -1.0] {
                let (x, y, z) = (half.x, half.y * s, s * (half.z + r));
                m.quad([v3(-x, -y, z), v3(x, -y, z), v3(x, y, z), v3(-x, y, z)]);
            }
            m.verts.rotate_right(8);
            let w = (n + 1) * (2 * n + 1);
            for t in &mut m.tris { for i in t { *i = (*i + 8 - w as u32) % 8; } }
        }
        let first = m.verts.len() as u32 - ((n + 1) * (2 * n + 1)) as u32;
        let w = 2 * n as u32 + 1;
        for i in 0..n as u32 { for j in 0..w - 1 { let a = first + i * w + j; m.tris.extend([[a, a + 1, a + w + 1], [a, a + w + 1, a + w]]); } }
        m
    }
    /// Splits edges until none is longer than `h`: a flat CAD face has two triangles, too few
    /// to bend.
    pub fn refined(self, h: f32) -> Mesh { self.refined_from(h).0 }
    /// [`Mesh::refined`], with the triangle each new one is a piece of.
    pub fn refined_from(mut self, h: f32) -> (Mesh, Vec<u32>) {
        let mut from: Vec<u32> = (0..self.tris.len() as u32).collect();
        loop {
            let mut mid: HashMap<(u32, u32), u32> = HashMap::new();
            let mut out = Vec::with_capacity(self.tris.len() * 2);
            let mut whence = Vec::with_capacity(self.tris.len() * 2);
            let verts = &mut self.verts;
            for (t, of) in self.tris.iter().zip(&from) {
                let mut m = [None; 3];
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    let (pa, pb) = (verts[a as usize], verts[b as usize]);
                    if (pb - pa).len() > h * 1.0001 {
                        m[k] = Some(*mid.entry((a.min(b), a.max(b))).or_insert_with(|| { verts.push((pa + pb) * 0.5); verts.len() as u32 - 1 }));
                    }
                }
                match (m[0], m[1], m[2]) {
                    (None, None, None) => out.push(*t),
                    (Some(a), Some(b), Some(c)) => out.extend([[t[0], a, c], [a, t[1], b], [c, b, t[2]], [a, b, c]]),
                    _ => {
                        // turn the triangle so that its first edge is split and its last is not
                        let k = (0..3).find(|&k| m[k].is_some() && m[(k + 2) % 3].is_none()).unwrap_or(0);
                        let (p, q, r) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                        let a = m[k].unwrap_or(p);
                        match m[(k + 1) % 3] {
                            Some(b) => out.extend([[p, a, r], [a, b, r], [a, q, b]]),
                            None => out.extend([[p, a, r], [a, q, r]]),
                        }
                    }
                }
                whence.resize(out.len(), *of);
            }
            (self.tris, from) = (out, whence);
            if mid.is_empty() { return (self, from); }
        }
    }
    pub fn bounds(&self) -> (V3, V3) {
        let f = f32::INFINITY;
        self.verts.iter().fold((v3(f, f, f), v3(-f, -f, -f)), |(a, b), p| (v3(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)), v3(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z))))
    }
    /// Where the vertical line through (x, y) crosses the mesh: height and side (+1 going in).
    pub fn crossings(&self, x: f32, y: f32) -> Vec<(f32, i32)> {
        let mut out = Vec::new();
        for t in &self.tris {
            let [a, b, c] = t.map(|i| self.verts[i as usize]);
            let side = |p: V3, q: V3| (q.x - p.x) * (y - p.y) - (q.y - p.y) * (x - p.x);
            let (u, v, w) = (side(b, c), side(c, a), side(a, b));
            if (u > 0.0 && v > 0.0 && w > 0.0) || (u < 0.0 && v < 0.0 && w < 0.0) {
                let s = u + v + w;
                out.push(((a.z * u + b.z * v + c.z * w) / s, if s > 0.0 { -1 } else { 1 }));
            }
        }
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        out
    }
    pub fn normals(verts: &[V3], tris: &[[u32; 3]], out: &mut Vec<V3>) {
        out.clear();
        out.resize(verts.len(), V3::ZERO);
        for t in tris {
            let [a, b, c] = t.map(|i| verts[i as usize]);
            let n = (b - a).cross(c - a);
            for i in t { out[*i as usize] += n; }
        }
        for n in out { *n = n.unit(); }
    }
}
