//! How calm the fabric is: its fastest point, how far it stretches and what crosses, over time.
use softcore_demo::Scene;
fn main() {
    let a: Vec<f32> = std::env::args().skip(1).map(|a| a.parse().unwrap_or(0.0)).collect();
    let mut s = Scene::new(a[0] as u32, [a[1], a[2], a[3], a[4], 0.0, 0.0]);
    let (mut ms, mut worst, mut n) = (0.0f64, 0.0f64, 0);
    let mut crossed = (0, 0); // the most in any frame, and in how many frames
    for f in 0..(a[5] * 60.0) as usize {
        let t = std::time::Instant::now();
        s.frame();
        let t = t.elapsed().as_secs_f64() * 1e3; ms += t; worst = worst.max(t); n += 1;
        let c: usize = s.world.cloths.iter().map(|c| c.crossings()).sum();
        crossed = (crossed.0.max(c), crossed.1 + (c > 0) as u32);
        if (f + 1) % 30 == 0 {
            let all: Vec<String> = s.world.cloths.iter().map(|c| {
                let k = (0..c.x.len()).max_by(|a, b| c.v[*a].len2().total_cmp(&c.v[*b].len2())).unwrap();
                format!("{:.2} m/s at [{:.0} {:.0}]{} stretch {:.1} % crossed {}", c.speed(), c.flat[k][0] * 1e3, c.flat[k][1] * 1e3, if k >= c.fabric_points { " batten" } else { "" }, c.strain() * 100.0, c.crossings()) + &{ let mut d = 0.0f32; for r in s.world.rigids.iter().filter(|r| r.collides) { for t in &c.tris { let p = t.map(|i| c.x[i as usize]); for q in [(p[0] + p[1]) * 0.5, (p[1] + p[2]) * 0.5, (p[2] + p[0]) * 0.5, (p[0] + p[1] + p[2]) * (1.0 / 3.0)] { d = d.max(-r.distance(q).0); } } } format!(" part shows {:.2} mm", d * 1e3) }
            }).collect();
            if a.len() > 6 { for c in &s.world.cloths { for (p, q, e, way) in c.strained(a[6] as usize) { print!("  [{:.1} {:.1}]-[{:.1} {:.1}] {:.0} % way {way}", p[0] * 1e3, p[1] * 1e3, q[0] * 1e3, q[1] * 1e3, e * 100.0); } println!(); } }
            println!("{:.1} s: {}", (f + 1) as f32 / 60.0, all.join(" | "));
        }
    }
    println!("crossed {} at most, in {} of {n} frames; {:.1} ms a frame, {worst:.1} at worst, {:?} points", crossed.0, crossed.1, ms / n as f64, s.world.cloths.iter().map(|c| c.x.len()).collect::<Vec<_>>());
}
