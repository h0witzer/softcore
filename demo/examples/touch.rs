//! Every scene run for a while: how deep any drawn point of a soft part gets into any stiff part's
//! own mesh, and the time a frame takes.
use softcore_demo::Scene;
fn main() {
    let only = std::env::args().nth(1);
    for (name, kind, set, seconds) in [
        ("hose", 0, [620.0, 1.0, 0.0, 1.0], 12.0), ("gripper, ball", 1, [9.0, 0.0, 0.8, 0.8], 9.0), ("gripper, block", 1, [9.0, 1.0, 0.8, 0.8], 9.0), ("gripper, vase", 1, [9.0, 2.0, 0.8, 0.8], 9.0),
        ("boot, 45 degrees", 3, [45.0, 1.0, 0.0, 0.0], 8.0), ("boot, 60 degrees", 3, [60.0, 1.0, 0.0, 0.0], 8.0), ("springs", 4, [30.0, 1.0, 0.0, 0.0], 8.0),
    ] {
        if only.as_ref().is_some_and(|o| !name.starts_with(o.as_str())) { continue; }
        let mut s = Scene::new(kind, [set[0], set[1], set[2], set[3], 0.0, 0.0]);
        let deep = |s: &Scene, most: &mut Vec<f32>| {
            for (k, r) in s.world.rigids.iter().enumerate().filter(|(_, r)| r.shape.is_some() && r.collides) {
                if most.len() <= k { most.resize(k + 1, 0.0); }
                for v in s.soft().into_iter().flatten() { most[k] = most[k].max(-r.distance(s.verts[v]).0); }
            }
        };
        let (mut at_rest, mut most, mut ms, mut worst) = (vec![], vec![], 0.0, 0.0f64);
        deep(&s, &mut at_rest);
        let frames = (seconds * 60.0) as usize;
        for f in 0..frames {
            let t = std::time::Instant::now();
            s.frame();
            let now = t.elapsed().as_secs_f64() * 1e3;
            ms += now / frames as f64;
            worst = worst.max(now);
            if f % 6 == 0 { deep(&s, &mut most); }
        }
        let list = |v: &[f32]| v.iter().map(|d| format!("{:.2}", d * 1e3)).collect::<Vec<_>>().join(" ");
        println!("{name}: into each part, mm: {} (as modeled: {}); {ms:.1} ms a frame, {worst:.1} at worst; part at z {:.1}", list(&most), list(&at_rest), s.stats[1]);
    }
}
