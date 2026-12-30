//! A soft part held at two ends beside the stiff parts that hold it, all from STL files (mm): how
//! deep it goes into them as the second one turns about the origin, touching them and not.
//! `beside soft.stl first.stl second.stl x|y MPa "x,y,z of a point on each held face" ... degrees...`
//! Held at one end only and moved against another part, by "x,y,z" mm in half a second each:
//! `beside soft.stl - other.stl slide MPa "x,y,z of a point on the held face" "x,y,z"...`
use softcore::part::{Place, Soft, Straight, Stuff};
use softcore::{v3, Mesh, Quat, Solid, V3};
use std::sync::Arc;

fn stl(path: &str) -> Mesh {
    let b = std::fs::read(path).unwrap_or_default();
    let (mut m, f) = (Mesh { verts: vec![], tris: vec![] }, |at: usize| f32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]) * 1e-3);
    let mut seen = std::collections::HashMap::new();
    for t in 0..(b.len().saturating_sub(84)) / 50 {
        let tri = std::array::from_fn(|k| {
            let at = 84 + t * 50 + 12 + k * 12;
            let v = v3(f(at), f(at + 4), f(at + 8));
            *seen.entry([v.x, v.y, v.z].map(f32::to_bits)).or_insert_with(|| { m.verts.push(v); m.verts.len() as u32 - 1 })
        });
        m.tris.push(tri);
    }
    m
}
/// The triangles in the flat face through the one nearest to `p`.
fn face(m: &Mesh, p: V3) -> Vec<u32> {
    let way = |t: &[u32; 3]| { let v = t.map(|i| m.verts[i as usize]); (v[1] - v[0]).cross(v[2] - v[0]).unit() };
    let off = |t: &[u32; 3]| { let v = t.map(|i| m.verts[i as usize]); let n = way(t); let c = (v[0] + v[1] + v[2]) * (1.0 / 3.0); (n.dot(p - c).abs(), (p - c).len()) };
    let near = m.tris.iter().filter(|t| off(t).0 < 2e-5).min_by(|a, b| off(a).1.total_cmp(&off(b).1)).map(way).unwrap_or(V3::Z);
    (0..m.tris.len() as u32).filter(|t| { let t = &m.tris[*t as usize]; way(t).dot(near) > 0.999 && off(t).0 < 2e-5 }).collect()
}
fn at(s: &str) -> V3 { let v: Vec<f32> = s.split(',').filter_map(|v| v.parse().ok()).collect(); v3(v[0], v[1], v[2]) * 1e-3 }
fn slide(soft: &Mesh, other: &Mesh, stuff: Stuff, to: &[String]) {
    let part = match Straight::measure(soft, stuff, &[face(soft, at(&to[0]))], 12000.0) { Ok(p) => Arc::new(p), Err(e) => return println!("{e}") };
    let mut s = Soft::among(part, (Quat::ID, V3::ZERO), &[None], &[Arc::new(Solid::new(other))]);
    let mut from = V3::ZERO;
    for step in to[1..].iter().map(|s| at(s)) {
        let (mut worst, mut slow, mut all) = (0.0f32, 0.0f64, 0.0);
        for f in 1..=60 {
            let t = std::time::Instant::now();
            s.go(&[(Quat::ID, from.lerp(step, (f as f32 / 30.0).min(1.0))), (Quat::ID, V3::ZERO)], 1.0 / 60.0);
            let ms = t.elapsed().as_secs_f64() * 1e3;
            (slow, all) = (slow.max(ms), all + ms / 60.0);
            worst = worst.max(s.deepest_in(1));
        }
        from = step;
        println!("moved by {:.0} {:.0} {:.0} mm: {:.2} mm in, {:.2} at worst on the way; pushes with {:.2} N; a frame {all:.1} ms, {slow:.1} at worst", step.x * 1e3, step.y * 1e3, step.z * 1e3, s.deepest_in(1) * 1e3, worst * 1e3, s.force().len());
    }
}
fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (soft, first, second) = (stl(&a[0]), stl(&a[1]), stl(&a[2]));
    let stuff = Stuff { young: a[4].parse::<f64>().unwrap_or(4.0) * 1e6, poisson: 0.45, density: 1100.0 };
    if a[3] == "slide" { return slide(&soft, &second, stuff, &a[5..]); }
    let axis = if a[3] == "x" { V3::X } else { V3::Y };
    let held = [face(&soft, at(&a[5])), face(&soft, at(&a[6]))];
    println!("{} triangles, held by {} and {}", soft.tris.len(), held[0].len(), held[1].len());
    let part = match Straight::measure(&soft, stuff, &held, 12000.0) { Ok(p) => Arc::new(p), Err(e) => return println!("{e}") };
    let shapes = [Some(Arc::new(Solid::new(&first))), Some(Arc::new(Solid::new(&second)))];
    for touches in [false, true] {
        let mut s = Soft::among(part.clone(), (Quat::ID, V3::ZERO), &shapes, &[]);
        if touches { s.go(&[(Quat::ID, V3::ZERO), (Quat::ID, V3::ZERO)], 1.0 / 60.0); }
        for deg in a[7..].iter().filter_map(|d| d.parse::<f32>().ok()) {
            let to: [Place; 2] = [(Quat::ID, V3::ZERO), (Quat::turn(axis, deg.to_radians()), V3::ZERO)];
            let from = s.holds()[1].0;
            let (mut worst, mut slow) = (0.0f32, 0.0f64);
            for f in 1..=60 {
                let k = (f as f32 / 30.0).min(1.0);
                let t = std::time::Instant::now();
                if touches { s.go(&[to[0], (from.blend(to[1].0, k), V3::ZERO)], 1.0 / 60.0); } else { s.drift(&[to[0], (from.blend(to[1].0, k), V3::ZERO)], 1.0 / 60.0); }
                slow = slow.max(t.elapsed().as_secs_f64() * 1e3);
                if f % 6 == 0 { worst = worst.max(s.deepest_in(0).max(s.deepest_in(1))); }
            }
            println!("{} at {deg:3} degrees: {:.2} mm into the first, {:.2} into the second; {:.2} at worst on the way; a frame {slow:.1} ms at worst", if touches { "touching" } else { "not     " }, s.deepest_in(0) * 1e3, s.deepest_in(1) * 1e3, worst * 1e3);
        }
    }
}
