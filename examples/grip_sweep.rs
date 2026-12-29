//! How hard two pads press a ball, by steps a frame, against Hertz.
use softcore::*;
fn main() {
    let e = 3e5f32;
    println!("Hertz, one side, 4 mm: {:.1} N", 4.0 / 3.0 * e / (1.0 - 0.45f32 * 0.45) * 0.02f32.sqrt() * 0.004f32.powf(1.5));
    for cell in [0.005f32, 0.0067] { for sub in [30usize, 40] {
        let mut w = World::new(); w.gravity = v3(0., 0., 0.);
        let ball = w.add_part(Rigid::free(V3::ZERO, V3::ZERO, 0.02, 0.05));
        for s in [-1.0f32, 1.0] {
            let jaw = w.add_part(Rigid::driven(v3(s * 0.045, 0.0, 0.0), V3::ZERO, 0.0).ghost());
            w.add_rubber(&Mesh::cuboid(v3(0.01, 0.015, 0.015)).moved(Quat::ID, v3(s * 0.032, 0.0, 0.0)), cell, Rubber { young: e, poisson: 0.45, density: 1100.0 }, move |p| (p.x * s > 0.0415).then_some(jaw), 0);
        }
        let (h, mut t, mut sum, mut n) = (1.0 / 60.0 / sub as f32, 0.0f32, 0.0, 0);
        let start = std::time::Instant::now();
        for _ in 0..60 * sub { t += h; w.step(h, |r| for (k, s) in [(1, -1.0f32), (2, 1.0)] { r[k].pos.x = s * (0.045 - 0.006 * (t / 0.4).min(1.0)); }); if t > 0.7 { sum += w.pressed[ball]; n += 1; } }
        let per = start.elapsed().as_secs_f64() / 60.0;
        println!("cell {:.1} mm, {sub:3} steps a frame: {:6.2} N a side, ball off by {:.2} mm, {:.2} ms a frame, {} tets, {:.0} ns a tet step", cell * 1e3, sum / n as f32 / 2.0, w.rigids[ball].pos.len() * 1e3, per * 1e3, w.sizes()[2], per * 1e9 / (sub * w.sizes()[2]) as f64);
    } }
}
