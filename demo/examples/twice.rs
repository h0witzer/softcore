//! Whether every scene comes out exactly the same each time it is run.
use softcore_demo::Scene;
fn main() {
    let sets = [[620.0, 1.0, 90.0, 1.0, 0.0, 0.0], [9.0, 2.0, 0.8, 0.8, 0.0, 0.0], [1.2, 3.0, 32.0, 3.0, 0.0, 0.0], [0.0; 6], [0.0; 6], [0.0; 6]];
    std::thread::scope(|s| for (kind, set) in sets.into_iter().enumerate() { s.spawn(move || {
        let run = || { let mut s = Scene::new(kind as u32, set); for _ in 0..90 { s.frame(); } s.verts.clone() };
        let (a, b) = std::thread::scope(|s| { let (a, b) = (s.spawn(run), s.spawn(run)); (a.join().unwrap(), b.join().unwrap()) });
        let far = a.iter().zip(&b).map(|(p, q)| (*p - *q).len()).fold(0.0, f32::max);
        println!("scene {kind}: {} vertices, {}", a.len(), if a == b { "the same both times".into() } else { format!("up to {:.2e} mm different, {} not numbers", far * 1e3, a.iter().filter(|p| !p.x.is_finite()).count()) });
    }); });
}
