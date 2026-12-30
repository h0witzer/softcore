//! A soft part taken along a given motion beside stiff parts, all from STL files (mm): how fast it
//! runs, how deep it goes into them, and how long it swings after the last of the motion.
//! `ride soft.stl MPa density motion.txt "hold" ["hold"] [- stiff.stl ...]`, with `~` for `-` to look at the stiff parts without touching them.
//! A hold is "x,y,z" on a flat face that is held, or "x,y,z,r": what lies within r of the point.
//! Each line of the motion is a sixtieth of a second: for each hold, where it has the whole part,
//! then where each stiff part is, as qx qy qz qw x y z (mm).
//! With one line only it stays there and is pulled by hand instead, at three places and every way.
use softcore::part::{Place, Soft, Straight, Stuff};
use softcore::{v3, Mesh, Quat, Solid, V3};
use std::sync::Arc;
use std::time::Instant;

fn stl(path: &str) -> Mesh {
    let b = std::fs::read(path).unwrap_or_else(|e| panic!("{path}: {e}"));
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
fn numbers(s: &str) -> Vec<f32> { s.split([',', ' ']).filter_map(|v| v.parse().ok()).collect() }
/// The triangles of a hold.
fn held(m: &Mesh, hold: &str) -> Vec<u32> {
    let h = numbers(hold);
    let p = v3(h[0], h[1], h[2]) * 1e-3;
    if let Some(r) = h.get(3) { return (0..m.tris.len() as u32).filter(|t| m.tris[*t as usize].iter().all(|i| (m.verts[*i as usize] - p).len() < r * 1e-3)).collect(); }
    let way = |t: &[u32; 3]| { let v = t.map(|i| m.verts[i as usize]); (v[1] - v[0]).cross(v[2] - v[0]).unit() };
    let off = |t: &[u32; 3]| { let v = t.map(|i| m.verts[i as usize]); let c = (v[0] + v[1] + v[2]) * (1.0 / 3.0); (way(t).dot(p - c).abs(), (p - c).len()) };
    let near = m.tris.iter().filter(|t| off(t).0 < 2e-5).min_by(|a, b| off(a).1.total_cmp(&off(b).1)).map(way).unwrap_or(V3::Z);
    (0..m.tris.len() as u32).filter(|t| { let t = &m.tris[*t as usize]; way(t).dot(near) > 0.999 && off(t).0 < 2e-5 }).collect()
}
/// Pulls a part at three places along it, each of six ways and by up to its whole size, and lets go.
fn by_hand(s: &mut Soft, step: &mut dyn FnMut(&mut Soft) -> bool) {
    let size = { let (lo, hi) = { let (mut v, mut n) = (vec![], vec![]); s.shape(&mut v, &mut n); v.iter().fold((v[0], v[0]), |(a, b), p| (v3(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)), v3(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z)))) }; (hi - lo).len() };
    let look = |s: &Soft| { let (mut v, mut n) = (vec![], vec![]); s.shape(&mut v, &mut n); v };
    let still = look(s);
    let place = |along: f32| (still.len() as f32 * along) as usize;
    for along in [0.25, 0.5, 0.8] {
        let (v, mut out, mut slow, mut fast, mut left, mut rest, mut all) = (place(along), vec![], 0.0f64, 0.0f64, 0.0f32, 0, 0.0);
        for far in [0.03, 0.1, 0.3, 1.0] {
            let mut came = [0.0f32; 2];
            for way in [V3::X, V3::X * -1.0, V3::Y, V3::Y * -1.0, V3::Z, V3::Z * -1.0] {
                for f in 0..60 {
                    s.pull(Some((v, still[v] + way * (size * far * (f as f32 / 15.0).min(1.0)))));
                    let t = Instant::now(); step(s); let ms = t.elapsed().as_secs_f64() * 1e3; (slow, all) = (slow.max(ms), all + ms);
                }
                let d = (look(s)[v] - still[v]).dot(way) * 1e3;
                came = [if came[0] == 0.0 { d } else { came[0].min(d) }, came[1].max(d)];
                s.pull(None);
                for f in 0..600 { let on = step(s); fast = fast.max(s.speed()); if !on { rest = rest.max(f); break; } if f == 599 { rest = 600; } }
                left = left.max(look(s).iter().zip(&still).map(|(a, b)| (*a - *b).len()).fold(0.0, f32::max) * 1e3);
            }
            out.push(format!("{:.0} mm: {:.1} to {:.1}", size * far * 1e3, came[0], came[1]));
        }
        println!("    pulled at {:.0} {:.0} {:.0} by {}; {:.1} ms a frame, {slow:.1} at worst, {fast:.1} m/s, still after {:.1} s, {left:.2} mm from where it was", still[v].x * 1e3, still[v].y * 1e3, still[v].z * 1e3, out.join(", "), all / 1440.0, rest as f32 / 60.0);
    }
}
fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let cut = a.iter().position(|s| s == "-" || s == "~").unwrap_or(a.len());
    let (soft, holds, stiff) = (stl(&a[0]), &a[4..cut], &a[(cut + 1).min(a.len())..]);
    let get = |i: usize, d: f64| a[i].parse().unwrap_or(d);
    let stuff = Stuff { young: get(1, 4.0) * 1e6, poisson: if get(1, 4.0) < 100.0 { 0.45 } else { 0.29 }, density: get(2, 1100.0) };
    let motion: Vec<Vec<Place>> = std::fs::read_to_string(&a[3]).expect("the motion").lines().map(|l| numbers(l).chunks_exact(7).map(|n| (Quat { v: v3(n[0], n[1], n[2]), w: n[3] }.unit(), v3(n[4], n[5], n[6]) * 1e-3)).collect()).collect();
    let on: Vec<Vec<u32>> = holds.iter().map(|h| held(&soft, h)).collect();
    let t = Instant::now();
    let part = match Straight::measure(&soft, stuff, &on, 12000.0) { Ok(p) => Arc::new(p), Err(e) => return println!("{}: {e}", a[0]) };
    println!("{}: {} triangles, {} shown, held by {:?}; measured in {:.1} s", a[0], soft.tris.len(), part.triangles().0.len(), on.iter().map(Vec::len).collect::<Vec<_>>(), t.elapsed().as_secs_f64());
    let shapes: Vec<Arc<Solid>> = stiff.iter().map(|s| Arc::new(Solid::new(&stl(s)))).collect();
    for touches in [false, true] {
        if touches && (shapes.is_empty() || a[cut] == "~") { continue; }
        let mut s = Soft::among(part.clone(), motion[0][0], &vec![None; on.len()], &shapes);
        let step = |s: &mut Soft, to: &[Place]| if touches { s.go(to, 1.0 / 60.0) } else { s.drift(to, 1.0 / 60.0) };
        for _ in 0..600 { if !step(&mut s, &motion[0]) { break; } }
        if motion.len() == 1 { by_hand(&mut s, &mut |s| step(s, &motion[0])); continue; }
        let (mut slow, mut all, mut deep) = (0.0f64, 0.0, vec![(0.0f32, 0usize); stiff.len()]);
        for (f, to) in motion.iter().enumerate() {
            let t = Instant::now();
            step(&mut s, to);
            let ms = t.elapsed().as_secs_f64() * 1e3;
            (slow, all) = (slow.max(ms), all + ms);
            if f % 6 == 0 { for (k, d) in deep.iter_mut().enumerate() { let x = s.deepest_in(on.len() + k); if x > d.0 { *d = (x, f); } } }
        }
        let rest = (0..1200).find(|_| !step(&mut s, &motion[motion.len() - 1]));
        let deep: Vec<String> = deep.iter().zip(stiff).map(|(d, n)| format!("{:.2} mm into {} at {:.1} s", d.0 * 1e3, n.rsplit(['/', '\\']).next().unwrap_or(n), d.1 as f32 / 60.0)).collect();
        println!("  {}: a frame {:.1} ms, {slow:.1} at worst; still {} after; {}", if touches { "touching" } else { "alone   " }, all / motion.len() as f64, rest.map_or("moving 20 s".into(), |r| format!("{:.1} s", r as f32 / 60.0)), deep.join(", "));
    }
}
