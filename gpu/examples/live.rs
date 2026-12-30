//! The page's scenes on the card, without the page: live <scene> <seconds> <a> <b> <c> <d>. Says how many layers cross, how
//! fast it is and what is still moving.
use softcore_demo::{live, Scene};
use softcore_gpu::*;
fn main() {
    let a: Vec<f32> = std::env::args().skip(1).map(|v| v.parse().unwrap()).collect(); let set = [a[2], a[3], a[4], a[5], 0.0, 0.0]; let mut s = Scene::new(a[0] as u32, set); let (d, q) = open();
    let l = s.live.as_ref().unwrap(); let (lay, mut given) = (l.lay.clone(), l.set); if let Some(l) = a.get(6) { given.loss = *l; } let mut g = Solver::new(&d, &q, &lay, NET, given); println!("{} points and {} held ones, {} triangles of parts", lay.x.len(), g.card.start[1].0 / 16, lay.parts.iter().map(|p| p.tris.len()).sum::<usize>());
    for (i, p) in lay.parts.iter().enumerate() { println!("  part {i}: {} triangles, {} sharp points", p.tris.len(), p.sharp_points(0.0075 * 1.14, given.near)); }
    let mut most = 0; let mut times = vec![]; let mut stopped = 0;
    for f in 0..(a[1] * 60.0) as usize {
        let (w, pose) = s.ahead(); g.card.set = Settings { loss: given.loss, ..w }; let t = std::time::Instant::now(); g.run(live::STEPS, |k, p| pose[k as usize][p]); let (x, c) = g.read(); times.push(t.elapsed().as_secs_f64() * 1e3); s.took_from(x); stopped += c[2]; if f % 30 == 29 { print!("{:.0} ", s.stats[1]); }
        if f % 5 == 0 { most = most.max(s.world.cloths.iter().map(|c| c.crossings()).sum()); }
    }
    times.sort_by(f64::total_cmp); println!("mm/s\ncrossings {most}, stopped {} not searched {}, {:.1} ms a frame, stats {:?}", stopped & 65535, stopped >> 16, times[times.len() / 2], s.stats);
    g.watch(); let (_, pose) = s.ahead(); g.run(live::STEPS, |k, p| pose[k as usize][p]); g.read(); println!("on the card: {}", g.times().iter().map(|t| format!("{} {:.2}", t.0, t.1)).collect::<Vec<_>>().join(", "));
}
