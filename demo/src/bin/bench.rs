//! Each scene for 12 s: time a frame, and whether it stays sane.
use softcore_demo::Scene;
fn main() {
    for (name, kind, set) in [("hose on an arm", 0, [620.0, 1.0, 0.0, 1.0, 0.0, 0.0]), ("hose twisted 360", 0, [620.0, 1.0, 360.0, 1.0, 0.0, 0.0]), ("hose too short", 0, [480.0, 1.0, 0.0, 1.0, 0.0, 0.0]), ("short, stiff, fast", 0, [480.0, 4.0, 0.0, 3.0, 0.0, 0.0]), ("limp, twisted 720", 0, [900.0, 0.3, 720.0, 2.0, 0.0, 0.0]), ("gripper, ball", 1, [9.0, 0.0, 0.8, 0.8, 0.0, 0.0]), ("gripper, block", 1, [9.0, 1.0, 0.8, 0.8, 0.0, 0.0]), ("flapping wings", 2, [2.0, 3.0, 35.0, 3.0, 0.0, 0.0]), ("wings, 4 beats, still air", 2, [4.0, 0.0, 45.0, 3.0, 0.0, 0.0]), ("wings, 5 beats, 10 m/s", 2, [5.0, 10.0, 60.0, 0.0, 0.0, 0.0])] {
        let mut s = Scene::new(kind, set);
        let (mut worst, mut sum, mut far, mut notes) = (0.0f64, 0.0, 0.0f32, String::new());
        for f in 0..720 {
            let c = std::time::Instant::now();
            s.frame();
            let ms = c.elapsed().as_secs_f64() * 1e3;
            sum += ms; worst = worst.max(ms);
            far = s.verts.iter().map(|v| if v.len().is_finite() { v.len() } else { f32::INFINITY }).fold(far, f32::max);
            if [110, 200, 300, 390, 530].contains(&f) { notes += &format!(" [{:.1}s {:.3} {:.3}]", f as f32 / 60.0, s.stats[0], s.stats[1]); }
        }
        println!("{name}: {:.2} ms a frame, worst {worst:.2}; particles, links, tets, segments, contacts {:?}; farthest point {far:.2} m;{notes}", sum / 720.0, s.world.sizes());
    }
    // rough handling: grab points all along each soft part and swing them round, through the parts
    for (name, kind, set) in [("hose", 0, [620.0, 1.0, 0.0, 1.0, 0.0, 0.0]), ("long limp hose", 0, [900.0, 0.3, 360.0, 3.0, 0.0, 0.0]), ("short hose", 0, [480.0, 4.0, 0.0, 3.0, 0.0, 0.0]), ("gripper", 1, [9.0, 0.0, 0.8, 0.8, 0.0, 0.0]), ("wings", 2, [3.0, 6.0, 40.0, 0.0, 0.0, 0.0])] {
        let mut s = Scene::new(kind, set);
        let (mut far, mut after) = (0.0f32, 0.0f32);
        let reach = |s: &Scene| s.verts.iter().map(|v| if v.len().is_finite() { v.len() } else { f32::INFINITY }).fold(0.0, f32::max);
        for f in 0..1200 {
            let t = f as f32 / 60.0;
            if f >= 120 && f % 90 == 0 { let n = s.verts.len(); let v = (0..n).map(|i| (n - 1 - (f * 37 + i * 13) % n.min(3000)) % n).find(|&v| s.handle(v).is_some()); s.world.grab = v.and_then(|v| s.handle(v)).map(|h| (h, s.world.held_at(h))); }
            if let Some(g) = &mut s.world.grab { g.1 = softcore::v3(0.35 * (t * 5.0).sin(), 0.35 * (t * 7.0).cos(), 0.25 + 0.3 * (t * 3.0).sin()); }
            if f == 1000 { s.world.grab = None; }
            s.frame();
            far = far.max(reach(&s));
            if kind == 0 && [990, 1010, 1030, 1060, 1100, 1199].contains(&f) { print!("{:.1}s: {:.1}% R{:.0}  ", t, s.stats[1], s.stats[0]); }
            if f > 1150 { after = after.max(reach(&s)); }
        }
        println!("rough handling, {name}: farthest {far:.2} m, {after:.2} m once let go; stats {:.2} {:.2}{}", s.stats[0], s.stats[1], if far > 1.2 { "   BROKE" } else { "" });
    }
}
