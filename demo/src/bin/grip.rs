//! The gripper's squeeze and lift, by steps a frame and settings.
use softcore_demo::Scene;
fn main() {
    let runs: Vec<_> = [(60usize, 0.8f32, 9.0f32, 0.0f32), (60, 0.8, 9.0, 1.0), (60, 0.4, 9.0, 0.0), (60, 1.2, 9.0, 0.0), (60, 0.8, 15.0, 0.0), (60, 0.8, 4.0, 0.0), (200, 0.8, 9.0, 0.0)].into_iter().map(|(steps, e, sq, part)| std::thread::spawn(move || {
        let mut s = Scene::new(1, [sq, part, 0.8, e, 0.0, 0.0]);
        s.steps = steps;
        let mut out = format!("steps {steps}, {e} MPa, squeeze {sq}, part {part}:");
        for f in 1..=330 { s.frame(); if [126, 330].contains(&f) { let p = &s.world.rigids[2].pos; out += &format!("\n   {:.2}s force {:.2} N, part at {:.1} {:.1} {:.1} mm", f as f32 / 60.0, s.stats[0], p.x * 1e3, p.y * 1e3, p.z * 1e3); } }
        out
    })).collect();
    for r in runs { println!("{}", r.join().unwrap_or_default()); }
}
