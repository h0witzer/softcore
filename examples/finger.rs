//! A silicone finger held at its base and pressed sideways against a ball, as an application runs
//! it ([`softcore::part`]): how deep it goes in, how long a frame takes, whether it comes back.
//! `finger [MPa] [press mm] [cubes]`
use softcore::part::{Place, Soft, Straight, Stuff};
use softcore::{v3, Mesh, Quat, Solid, V3};
use std::sync::Arc;
use std::time::Instant;

fn main() {
    let a: Vec<f32> = std::env::args().skip(1).filter_map(|v| v.parse().ok()).collect();
    let get = |i: usize, d: f32| a.get(i).copied().unwrap_or(d);
    let (young, press, cubes) = (get(0, 1.5) as f64 * 1e6, get(1, 12.0) * 1e-3, get(2, 12000.0) as f64);
    // 9 mm thick along x, 16 wide, 70 long, hanging down from its base at z 0
    let mesh = Mesh::cuboid(v3(4.5e-3, 8e-3, 35e-3)).moved(Quat::ID, V3::Z * -35e-3);
    let base = (0..mesh.tris.len() as u32).filter(|t| mesh.tris[*t as usize].iter().all(|i| mesh.verts[*i as usize].z.abs() < 1e-6)).collect();
    let t = Instant::now();
    let part = match Straight::measure(&mesh, Stuff { young, poisson: 0.45, density: 1100.0 }, &[base], cubes) { Ok(p) => Arc::new(p), Err(e) => return println!("{e}") };
    println!("measured in {:.1} s, {} cubes, {} triangles", t.elapsed().as_secs_f64(), part.cubes(), part.triangles().0.len());
    let r = 24e-3f32;
    let round: Vec<[f32; 2]> = (0..=24).map(|k| { let t = std::f32::consts::PI * k as f32 / 24.0; [r * t.sin(), -r * t.cos()] }).collect();
    let t = Instant::now();
    let ball = Arc::new(Solid::new(&Mesh::lathe(&round, 48)));
    println!("the ball's shape in {:.0} ms", t.elapsed().as_secs_f64() * 1e3);
    let mut soft = Soft::among(part, (Quat::ID, V3::ZERO), &[None], &[ball]);
    let straight = { let mut v = vec![]; soft.shape(&mut v, &mut vec![]); v };
    let (mut verts, mut normals) = (vec![], vec![]);
    let (mut slow, mut all, mut frames, mut deep) = (0.0f64, 0.0, 0, 0.0f32);
    for frame in 0..60 * 8 {
        let t = frame as f32 / 60.0;
        // pressed on in half a second and held; let go; then hit four times a second; let go
        let s = match t { t if t < 0.5 => t / 0.5, t if t < 2.0 => 1.0, t if t < 2.1 => 1.0 - (t - 2.0) / 0.1, t if t < 3.5 => 0.0, t if t < 5.5 => 0.5 - 0.5 * (25.0 * (t - 3.5)).cos(), _ => 0.0 };
        // the ball stands below the base with its middle at two thirds of the finger; the finger comes to it
        let at: Place = (Quat::ID, V3::X * (press * s - 3e-3));
        let tick = Instant::now();
        let moves = soft.go(&[at, (Quat::ID, v3(4.5e-3 + r, 0.0, -48e-3))], 1.0 / 60.0);
        soft.shape(&mut verts, &mut normals);
        let ms = tick.elapsed().as_secs_f64() * 1e3;
        if moves { slow = slow.max(ms); all += ms; frames += 1; }
        let d = soft.deepest_in(1);
        if t > 0.1 { deep = deep.max(d); }
        if frame % 30 == 29 {
            let tip = verts.iter().zip(&straight).map(|(a, b)| (*a - *b - at.1).len()).fold(0.0, f32::max);
            println!("t {t:.1}: base {:5.1} mm, bent by {:5.2} mm, push {:.3} N, {:.2} mm deep, fastest {:.3} m/s, {ms:.2} ms{}", at.1.x * 1e3, tip * 1e3, soft.force().x.abs(), d * 1e3, soft.speed(), if moves { "" } else { ", asleep" });
        }
    }
    println!("deepest {:.2} mm; a frame {:.2} ms on average, {slow:.2} at worst", deep * 1e3, all / frames as f64);
}
