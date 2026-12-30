//! How a sheet hung by two corners swings when it is let go level: lively <fabric 0 to 3> <seconds> [steps a second, passes]... The
//! energy of its motion every tenth of a second and how far it is from where it should be, against many more steps and passes.
use softcore_demo::{live, Scene};
use softcore_gpu::*;
fn main() {
    let a: Vec<f32> = std::env::args().skip(1).map(|v| v.parse().unwrap()).collect(); let s = Scene::new(5, [a[0], 3.0, 0.0, 0.0, 0.0, 0.0]); let l = s.live.as_ref().unwrap(); let pose = live::poses(&s.world.rigids); let (d, q) = open();
    let run = |rate: f32, passes: u32, set: Settings| -> Vec<(f32, Vec<P>)> {
        let n = (rate / 60.0).round() as u32; let mut g = Solver::new(&d, &q, &l.lay, NET, Settings { rate, passes, most: n, layers: false, ..set }); let mut was = l.lay.x.clone(); let mut out = vec![];
        for f in 1..=(a[1] * 60.0) as usize { g.run(n, |_, p| pose[p]); let x = g.read().0; let e = x.iter().zip(&was).zip(&l.lay.mass).map(|((x, w), m)| 0.5 * m * (0..3).map(|k| ((x[k] - w[k]) * 60.0).powi(2)).sum::<f32>()).sum::<f32>(); was = x.clone(); if f % 6 == 0 { out.push((e * 1e3, x)); } } out
    };
    let file = format!("target/truth_{}_{}.bin", a[0], a[1]); let n = l.lay.x.len();
    let truth: Vec<(f32, Vec<P>)> = if let Ok(b) = std::fs::read(&file) { let v: Vec<f32> = b.chunks(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect(); v.chunks(3 * n + 1).map(|c| (c[0], c[1..].chunks(3).map(|p| [p[0], p[1], p[2]]).collect())).collect() }
        else { let t = run(4800.0, 12, l.set); std::fs::write(&file, t.iter().flat_map(|t| std::iter::once(t.0).chain(t.1.iter().flatten().copied())).flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>()).unwrap(); println!("truth written"); return; };
    println!("{:22} mJ {}", "near exact", truth.iter().map(|v| format!("{:3.0}", v.0)).collect::<Vec<_>>().join(" "));
    for c in a[2..].chunks(2) {
        let r = run(c[0], c[1] as u32, l.set); println!("{:22} mJ {}", format!("{} x {}", c[0], c[1]), r.iter().map(|v| format!("{:3.0}", v.0)).collect::<Vec<_>>().join(" "));
        let off = r.iter().zip(&truth).map(|(a, b)| (a.1.iter().zip(&b.1).map(|(p, q)| (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f32>()).sum::<f32>() / n as f32).sqrt() * 1e3).sum::<f32>() / r.len() as f32; let part = |a: usize, b: usize| r[a..b].iter().map(|v| v.0).sum::<f32>() / truth[a..b].iter().map(|v| v.0).sum::<f32>();
        println!("{:22} off {off:4.1} mm on average; energy of the first swing {:.2}, second {:.2}, after it {:.2} of what it should be", "", part(0, 6), part(6, 12), part(12, r.len()));
        println!("{:22} mm {}", "", r.iter().zip(&truth).map(|(a, b)| format!("{:3.0}", (a.1.iter().zip(&b.1).map(|(p, q)| (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f32>()).sum::<f32>() / n as f32).sqrt() * 1e3)).collect::<Vec<_>>().join(" "));
    }
}
