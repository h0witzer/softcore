//! A square of fabric taken by a pinch, as with the mouse, and thrown about: lifted, dragged down
//! against the floor, whipped sideways, pushed into itself. Counts what crosses in every frame.
use softcore::{v3, Grip};
use softcore_demo::Scene;
fn main() {
    // THROW: another set of pinches, since no two crumples cost the same
    let throw: usize = std::env::var("THROW").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    std::thread::scope(|s| for (name, fabric, on) in [("silk, ball", 0.0, 0.0), ("silk, block", 0.0, 2.0), ("cotton, table", 1.0, 1.0), ("wool, ball", 2.0, 0.0), ("canvas, block", 3.0, 2.0), ("silk, hung", 0.0, 3.0)] { s.spawn(move || {
        let mut s = Scene::new(5, [fabric, on, 0.0, 0.0, 0.0, 0.0]);
        let (mut most, mut frames, mut ms, mut worst, mut strain) = (0, 0, 0.0, 0.0f64, 0.0f32);
        let mut long = 0;
        let points = s.world.cloths[0].fabric_points;
        for f in 0..240 {
            let t = f as f32 / 60.0;
            // a new pinch every second, each at its own place on the piece
            let vert = ([0, points / 2, points - 1, points / 3][f / 60 % 4] + throw * 977) % points;
            let u = (t % 1.0) * 2.0;
            let p = s.world.cloths[0].x[vert];
            if u < 1e-6 { s.world.grab = None; }
            s.world.grab = if u < 0.4 { None } else if u < 0.8 { Some((Grip::Cloth { cloth: 0, vert }, v3(0.0, 0.0, 0.4))) } else if u < 1.2 { Some((Grip::Cloth { cloth: 0, vert }, v3(0.15, 0.1, 0.0))) } else if u < 1.6 { Some((Grip::Cloth { cloth: 0, vert }, v3(-0.2, -0.1, 0.1))) } else { Some((Grip::Cloth { cloth: 0, vert }, p + v3(0.0, 0.0, -0.05))) };
            let c = std::time::Instant::now();
            s.frame();
            let c = c.elapsed().as_secs_f64() * 1e3;
            (ms, worst) = (ms + c, worst.max(c));
            let c = s.world.cloths[0].crossings();
            (most, frames, strain) = (most.max(c), frames + (c > 0) as u32, strain.max(s.world.cloths[0].strain()));
            long += s.world.cloths[0].strained(usize::MAX).iter().filter(|l| l.2 > 0.1).count();
        }
        println!("{name}: crossed {most} at most, in {frames} of 240 frames; stretched {:.0} % at most, {:.1} threads' links over 10 % on average; {:.1} ms a frame, {worst:.0} at worst", strain * 100.0, long as f64 / 240.0, ms / 240.0);
    }); });
}
