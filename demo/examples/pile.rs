//! Fabric thrown into a pile with the mouse, then left alone: what a frame costs from half second to
//! half second, and whether anything crosses.
use softcore::{v3, Grip};
use softcore_demo::Scene;
fn main() {
    let fabric: f32 = std::env::args().nth(1).and_then(|a| a.parse().ok()).unwrap_or(0.0);
    let mut s = Scene::new(5, [fabric, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let vert = s.world.cloths[0].fabric_points / 3;
    let (mut ms, mut most) = (0.0, 0);
    for f in 0..360 {
        let t = f as f32 / 60.0;
        // held a second, thrown aside, thrown back low, let go
        s.world.grab = if (0.8..2.4).contains(&t) { Some((Grip::Cloth { cloth: 0, vert }, if t < 1.5 { v3(0.45, 0.1, 0.4) } else { v3(-0.3, -0.1, 0.05) })) } else { None };
        let c = std::time::Instant::now();
        s.frame();
        ms += c.elapsed().as_secs_f64() * 1e3;
        let cloth = &s.world.cloths[0];
        most = most.max(cloth.crossings());
        if f % 30 == 29 { println!("{:.1} s: {:.1} ms a frame, {:.2} m/s at most, crossed {most}", t, ms / 30.0, cloth.speed()); ms = 0.0; }
    }
}
