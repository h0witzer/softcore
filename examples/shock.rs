//! A shock absorber's spring: steel, flat ends, squashed between two seats, as an application runs
//! it ([`softcore::part`]). How long measuring it takes, how stiff it is against the spring
//! formula, and how it goes on when it is pressed until its coils touch.
//! `shock [wire mm] [mean diameter mm] [turns] [pitch mm] [cubes] [how much of the room, 0 to 1]`
use softcore::part::{Soft, Straight, Stuff};
use softcore::{v3, Mesh, Quat, V3};
use std::f32::consts::TAU;
use std::sync::Arc;
use std::time::Instant;

/// A coil along Z from 0, closed at both ends by a turn that lies flat.
fn spring(wire: f32, r: f32, turns: f32, pitch: f32, sides: usize) -> (Mesh, f32) {
    let ring = |z: f32| { let mut p: Vec<[f32; 2]> = (0..sides).map(|k| { let (s, c) = (TAU * k as f32 / sides as f32).sin_cos(); [r + wire / 2.0 * c, (z + wire / 2.0 * s).max(0.0)] }).collect(); p.dedup(); p };
    let high = turns * pitch + wire * 0.5;
    let mut m = Mesh::turned(&ring(wire * 0.25), 72);
    let n = (turns * 40.0) as usize;
    let path: Vec<V3> = (0..=n).map(|i| { let t = i as f32 / n as f32; let (s, c) = (TAU * turns * t).sin_cos(); v3(r * c, r * s, wire * 0.25 + (high - wire * 0.5) * t) }).collect();
    m.add(&Mesh::wire(&path, wire / 2.0, sides));
    let up = Mesh::turned(&ring(wire * 0.25), 72).moved(Quat::turn(V3::X, std::f32::consts::PI), V3::Z * high);
    m.add(&up);
    (m, high)
}
fn main() {
    let a: Vec<f32> = std::env::args().skip(1).filter_map(|v| v.parse().ok()).collect();
    let get = |i: usize, d: f32| a.get(i).copied().unwrap_or(d);
    let (wire, dia, turns, pitch) = (get(0, 8.0) * 1e-3, get(1, 50.0) * 1e-3, get(2, 6.0), get(3, 22.0) * 1e-3);
    let (cubes, share) = (get(4, 10000.0) as f64, get(5, 0.85));
    let (mesh, high) = spring(wire, dia / 2.0, turns, pitch, 14);
    let steel = Stuff { young: 206e9, poisson: 0.29, density: 7850.0 };
    // the flat of each end
    let flat = |z: f32| (0..mesh.tris.len() as u32).filter(|t| mesh.tris[*t as usize].iter().all(|i| (mesh.verts[*i as usize].z - z).abs() < 1e-6)).collect::<Vec<u32>>();
    let t = Instant::now();
    let part = match Straight::measure(&mesh, steel, &[flat(0.0), flat(high)], cubes) { Ok(p) => Arc::new(p), Err(e) => return println!("{e}") };
    println!("{:.1} mm high, measured in {:.1} s: {} cubes, {} triangles", high * 1e3, t.elapsed().as_secs_f64(), part.cubes(), part.triangles().0.len());
    let formula = (steel.young / (2.0 * (1.0 + steel.poisson))) as f32 * wire.powi(4) / (8.0 * dia.powi(3) * turns);
    let room = high - wire * (turns + 1.0);
    println!("formula {:.1} N/mm, room to squash about {:.1} mm", formula * 1e-3, room * 1e3);
    let mut soft = Soft::new(part, (Quat::ID, V3::ZERO), 2);
    let (mut verts, mut normals, mut t0) = (vec![], vec![], 0.0f32);
    let (mut slow, mut all, mut frames, mut rest) = (0.0f64, 0.0, 0, None);
    for frame in 0..(60 * 7) {
        t0 += 1.0 / 60.0;
        // down in 3 s, held 1 s, then let up in 0.1 s and rest
        let s = if t0 < 3.0 { t0 / 3.0 } else if t0 < 4.0 { 1.0 } else { (1.0 - (t0 - 4.0) / 0.1).max(0.0) };
        let down = share * room * s;
        let tick = Instant::now();
        let moves = soft.go(&[(Quat::ID, V3::ZERO), (Quat::ID, V3::Z * -down)], 1.0 / 60.0);
        soft.shape(&mut verts, &mut normals);
        let ms = tick.elapsed().as_secs_f64() * 1e3;
        if moves { slow = slow.max(ms); all += ms; frames += 1; } else if t0 > 4.2 { rest.get_or_insert(t0 - 4.1); }
        if frame % 30 == 29 {
            let (lo, hi) = Mesh { verts: verts.clone(), tris: vec![] }.bounds();
            let k = soft.force().z.abs() / down;
            println!("t {t0:.1} s, down {:5.1} mm: {:6.1} N/mm ({:+.1} %), widest {:.1} mm, z {:.1}..{:.1}, fastest {:.2} m/s, {ms:.1} ms", down * 1e3, k * 1e-3, (k / formula - 1.0) * 100.0, (hi.x - lo.x) * 1e3, lo.z * 1e3, hi.z * 1e3, soft.speed());
        }
    }
    println!("a frame {:.2} ms on average, {slow:.2} at worst; still {:.1} s after it was let go", all / frames as f64, rest.unwrap_or(f32::NAN));
}
