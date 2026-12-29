//! The flyer: canvas on ash battens that fan out from two hubs, flapping. Writes every frame for a picture.
//! wing <network> <out> <beats a second> <degrees> <frames> <rate> <passes> [size]
use softcore::{cloth::*, v3, Mesh, Quat, Rigid, V3};
use softcore_gpu::*;
fn main() {
    let a: Vec<String> = std::env::args().collect(); let n = |i: usize| a[i].parse::<f32>().unwrap(); let (beat, swing, frames) = (n(3), n(4).to_radians(), n(5) as usize); let size = if a.len() > 8 { n(8) } else { 0.0075 };
    let every = (n(6) / 60.0).round() as u32; let set = Settings { rate: n(6), passes: n(7) as u32, near: 0.0015, reach: 0.45 * size, most: every, keep: 0.8, ..Default::default() }; let mut s = Scene::default(); let mut rigids = vec![]; let mut laid = vec![];
    let up = V3::Z * 0.36; for _ in 0..2 { rigids.push(Rigid::driven(up, V3::ZERO, 0.0).ghost()); s.part(rigids.last().unwrap(), &Mesh::default()); }
    let fingers = [(0.10f32, 0.56f32, 0.007f32, 0.0045f32), (-0.27, 0.53, 0.005, 0.0028), (-0.66, 0.44, 0.005, 0.0024), (-1.08, 0.35, 0.005, 0.0022), (-1.50, 0.27, 0.005, 0.0022)];
    for (hub, side) in [(0usize, 1.0f32), (1, -1.0)] {
        let root = up + V3::Y * (side * 0.028); let way = |a: f32| v3(a.sin(), side * a.cos(), 0.0);
        let battens: Vec<Batten> = fingers.iter().map(|&(a, long, wide, thick)| Batten { from: root, to: root + way(a) * long, wide, thick, young: ASH.0, density: ASH.1, clamp: Some((hub, 0.03)) }).collect(); let mut m = Mesh::default();
        for (f, g) in fingers.iter().zip(&fingers[1..]) { for k in 0..=12 { if k == 0 && !m.verts.is_empty() { continue; } let t = k as f32 / 12.0; let edge = (way(f.0) * f.1).lerp(way(g.0) * g.1, t) * (1.0 - 0.42 * t * (1.0 - t)); m.verts.extend([root + edge.unit() * 0.022, root + edge]); } }
        for k in 0..m.verts.len() as u32 / 2 - 1 { let a = 2 * k; m.tris.extend([[a, a + 1, a + 3], [a, a + 3, a + 2]]); }
        let c = Cloth::new(&m, V3::Y, size, Fabric::CANVAS, &[], |_| None, &[]); laid.push(s.cloth(&c, &battens, |p| ((p - root).len() < 0.027).then_some(hub), &rigids, &set));
    }
    let (d, q) = open(); let net = if a[1] == "-" { NET.to_vec() } else { std::fs::read(&a[1]).unwrap() }; let mut g = Solver::new(&d, &q, &s, &net, set); let mut out: Vec<f32> = s.x.iter().flatten().copied().collect(); let mut times = vec![]; let (mut lost, mut top) = (0u64, [0u32; 2]);
    let turn = |k: usize, t: f32| { let e = (t / 1.0).min(1.0); let e = e * e * (3.0 - 2.0 * e); let a = e * (swing * (std::f32::consts::TAU * beat * t).sin() + 0.08); let mut r = rigids[k].clone(); r.q = Quat::turn(V3::X, if k == 0 { a } else { -a }); pose(&r) };
    for f in 0..frames { let t = std::time::Instant::now(); g.run(every, |k, p| turn(p, (f as u32 * every + k) as f32 / set.rate)); let (x, c) = g.read(); times.push(t.elapsed().as_secs_f64() * 1e3); out.extend(x.iter().flatten()); lost += c[2] as u64; top = [top[0].max(c[0]), top[1].max(c[1])]; }
    let w = |name: &str, b: Vec<u8>| std::fs::write(format!("{}{name}", a[2]), b).unwrap(); w(".x", out.iter().flat_map(|x| x.to_le_bytes()).collect()); w(".f", s.faces.iter().flatten().flat_map(|x| x.to_le_bytes()).collect()); w(".b", laid.iter().flat_map(|l| &l.battens).flat_map(|b| [b.start, b.end]).flat_map(|x| x.to_le_bytes()).collect());
    times.sort_by(f64::total_cmp); println!("{} points, {} faces, {:.2} ms a frame, pairs {top:?}, stopped {}, not searched {}", s.x.len(), s.faces.len(), times[times.len() / 2], lost & 65535, lost >> 16);
    g.watch(); g.run(every, |_, p| turn(p, 0.0)); g.read(); println!("on the card: {}", g.times().iter().map(|t| format!("{} {:.2}", t.0, t.1)).collect::<Vec<_>>().join(", "));
}
