//! Cuts the canvas of many random designs and says how good the worst pieces of the grid are: cut <how many> [about how many points].
use softcore_demo::{design::*, Scene};
fn main() {
    let a: Vec<u64> = std::env::args().skip(1).map(|v| v.parse().unwrap()).collect(); let many = a[0]; let points = a.get(1).map_or(softcore_demo::POINTS, |v| *v as f32); let workers = 8;
    let all: Vec<(u64, f32, f32, f32, usize)> = std::thread::scope(|s| { let w: Vec<_> = (0..workers).map(|k| s.spawn(move || (k..many).step_by(workers as usize).map(|i| {
        let d = Design::random(&mut Dice::new(i)); let area = d.area() * d.count() as f32; let s = Scene::of(d, points); let (mut flat, mut light, mut sum, mut turned) = (f32::MAX, f32::MAX, 0.0f32, 0);
        for c in &s.world.cloths {
            let step = c.step[0].min(c.step[1]); let mut mass = vec![0.0f32; c.fabric_points];
            for t in &c.tris { let p = t.map(|i| c.flat[i as usize]); let x = 0.5 * ((p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[1][1] - p[0][1]) * (p[2][0] - p[0][0])); sum += x; if x <= 0.0 { turned += 1; } let long = (0..3).map(|k| (p[k][0] - p[(k + 1) % 3][0]).hypot(p[k][1] - p[(k + 1) % 3][1])).fold(0.0, f32::max); flat = flat.min(2.0 * x / long / step); for i in t { mass[*i as usize] += x / 3.0 / (step * step); } }
            light = mass.iter().copied().fold(light, f32::min);
        }
        (i, flat, light, sum / area - 1.0, turned)
    }).collect::<Vec<_>>())).collect(); w.into_iter().flat_map(|w| w.join().unwrap()).collect() });
    let show = |name: &str, f: &dyn Fn(&(u64, f32, f32, f32, usize)) -> f32| { let mut v: Vec<(f32, u64)> = all.iter().map(|a| (f(a), a.0)).collect(); v.sort_by(|a, b| a.0.total_cmp(&b.0)); let n = v.len(); println!("{name:44} worst {}   1 in 100 below {:.3}, middle {:.3}", v[..5].iter().map(|v| format!("{:.4} (#{})", v.0, v.1)).collect::<Vec<_>>().join("  "), v[n / 100].0, v[n / 2].0); };
    show("height of the flattest triangle, in cells", &|a| a.1); show("lightest point, against a whole cell", &|a| a.2); show("area missing or doubled, as a loss", &|a| -a.3.abs()); show("triangles turned over, as a loss", &|a| -(a.4 as f32));
}
