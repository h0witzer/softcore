//! Soft parts that push back: a mass that only gravity and a soft part move, against paper.
use softcore::part::{Soft, Straight, Stuff, STEP};
use softcore::{v3, Mesh, Quat, V3};
use std::f64::consts::TAU;
use std::sync::Arc;
const G: f64 = 9.81;
const STEEL: Stuff = Stuff { young: 206e9, poisson: 0.29, density: 7850.0 };

/// A coil spring with a flat ring at either end, standing on its first, and how high it is.
fn spring(wire: f32, r: f32, turns: f32, pitch: f32, sides: usize) -> (Mesh, f32) {
    let round = std::f32::consts::TAU;
    let ring: Vec<[f32; 2]> = { let mut p: Vec<[f32; 2]> = (0..sides).map(|k| { let (s, c) = (round * k as f32 / sides as f32).sin_cos(); [r + wire / 2.0 * c, (wire * 0.25 + wire / 2.0 * s).max(0.0)] }).collect(); p.dedup(); p };
    let high = turns * pitch + wire * 0.5;
    let mut m = Mesh::turned(&ring, 72);
    let n = (turns * 40.0) as usize;
    let path: Vec<V3> = (0..=n).map(|i| { let t = i as f32 / n as f32; let (s, c) = (round * turns * t).sin_cos(); v3(r * c, r * s, wire * 0.25 + (high - wire * 0.5) * t) }).collect();
    m.add(&Mesh::wire(&path, wire / 2.0, sides));
    m.add(&Mesh::turned(&ring, 72).moved(Quat::turn(V3::X, std::f32::consts::PI), V3::Z * high));
    (m, high)
}
fn volume(m: &Mesh) -> f64 { m.tris.iter().map(|t| { let [a, b, c] = t.map(|i| m.verts[i as usize]); f64::from(a.dot(b.cross(c))) / 6.0 }).sum::<f64>().abs() }
/// Held at its two flat ends, the upper one first.
fn measured(mesh: &Mesh, high: f32, cubes: f64) -> Arc<Straight> {
    let flat = |z: f32| (0..mesh.tris.len() as u32).filter(|t| mesh.tris[*t as usize].iter().all(|i| (mesh.verts[*i as usize].z - z).abs() < 1e-6)).collect::<Vec<u32>>();
    Arc::new(Straight::measure(mesh, STEEL, &[flat(high), flat(0.0)], cubes).expect("held at two flat ends"))
}
/// The force on the upper end once it is held `z` higher.
fn held(part: &Arc<Straight>, z: f32) -> f64 {
    let mut s = Soft::new(part.clone(), (Quat::ID, V3::ZERO), 2);
    for i in 0..60 { s.go(&[(Quat::ID, V3::Z * (z * (i as f32 / 30.0).min(1.0))), (Quat::ID, V3::ZERO)], 1.0 / 60.0); }
    f64::from(s.force().z)
}
struct Swing { rest: f64, beats: f64, left: f64 }
/// A mass on a slider, on the upper end of the part, let go; `drag` in N s/m.
fn bounce(part: &Arc<Straight>, mass: f64, drag: f64, sag: f64, seconds: f64) -> Swing {
    let mut s = Soft::new(part.clone(), (Quat::ID, V3::ZERO), 2);
    let at = |z: f64| [(Quat::ID, V3::Z * z as f32), (Quat::ID, V3::ZERO)];
    let (h, n) = (STEP, (seconds / STEP) as usize);
    // the mass goes by the same rule as the part: this step from the two before it
    let (mut z, mut v, mut before) = (0.0f64, 0.0f64, None);
    let (mut down, mut late, mut early) = (vec![], [f64::MAX, f64::MIN], [f64::MAX, f64::MIN]);
    for i in 0..n {
        let (go, per) = match before { Some((moved, was)) => (moved / 3.0 + 8.0 / 9.0 * h * v - 2.0 / 9.0 * h * was - 4.0 / 9.0 * h * h * G, 2.25 / (h * h)), None => (h * v - h * h * G, 1.0 / (h * h)) };
        let lean = s.lean(&at(z + go), h);
        let slow = drag * 1.5 / h;
        let more = (lean.force[0][2] - slow * go) / (mass * per + lean.stiff[0][0][2][2] + slow);
        let moved = go + more;
        s.follow(&at(z + moved), h);
        let now = match before { Some((m, _)) => (1.5 * moved - 0.5 * m) / h, None => moved / h };
        (before, v) = (Some((moved, v)), now);
        if z > sag && z + moved <= sag { down.push(i as f64 * h); }
        z += moved;
        for (span, on) in [(&mut early, i < n / 10), (&mut late, i > n * 9 / 10)] { if on { *span = [span[0].min(z), span[1].max(z)]; } }
        assert!(z.is_finite() && z.abs() < 100.0 * sag.abs(), "{mass} kg flew off after {i} steps: {z}");
    }
    let beats = if down.len() > 2 { (down.len() - 1) as f64 / (down[down.len() - 1] - down[0]) } else { 0.0 };
    Swing { rest: 0.5 * (late[0] + late[1]), beats, left: (late[1] - late[0]) / (early[1] - early[0]) }
}
/// Beats a second of a mass on a spring that has mass itself.
fn paper(k: f64, own: f64, mass: f64) -> f64 {
    let (mut lo, mut hi) = (0.0, TAU / 4.0);
    for _ in 0..60 { let x = 0.5 * (lo + hi); if x * f64::tan(x) < own / mass { lo = x; } else { hi = x; } }
    lo * (k / own).sqrt() / TAU
}

/// A mass on a shock absorber's spring bobs as often and rests as low as it should, from 50 kg down to
/// 20 g, twenty times lighter than the spring itself, and keeps bobbing for as long as the spring does.
#[test]
fn a_mass_on_a_spring_bobs_as_it_should() {
    let (mesh, high) = spring(8e-3, 28e-3, 6.0, 22e-3, 14);
    let part = measured(&mesh, high, 10000.0);
    let own = STEEL.density * volume(&mesh);
    let k = (held(&part, -2e-3) - held(&part, 0.0)) / 2e-3;
    println!("{:.1} N/mm, {own:.3} kg", k * 1e-3);
    std::thread::scope(|s| for mass in [50.0, 10.0, 1.0, 0.1, 0.02] { let part = &part; s.spawn(move || {
        let (sag, want) = (-(mass + own / 2.0) * G / k, paper(k, own, mass));
        let free = bounce(part, mass, 0.0, sag, 2.0);
        let calm = bounce(part, mass, 0.4 * (k * (mass + own / 3.0)).sqrt(), sag, 2.0);
        println!("{mass:5.2} kg: {:6.2} beats a second, paper {want:6.2}; {:5.1} % left after 2 s; rests {:.4} mm down, paper {:.4}", free.beats, 100.0 * free.left, -1e3 * calm.rest, -1e3 * sag);
        let near = if mass < 5.0 { 0.07 } else { 0.01 };
        assert!((free.beats / want - 1.0).abs() < near && (calm.rest / sag - 1.0).abs() < near, "{mass} kg");
        assert!(mass < 5.0 || free.left > 0.8, "a steel spring goes on");
    }); });
}

/// A mass on a taut steel cord.
#[test]
fn a_mass_on_a_taut_cord_holds() {
    let mesh = Mesh::wire(&(0..=40).map(|i| V3::Z * (0.2 * i as f32 / 40.0)).collect::<Vec<_>>(), 1.5e-3, 12);
    let part = measured(&mesh, 0.2, 6000.0);
    let own = STEEL.density * volume(&mesh);
    let k = (held(&part, -2e-5) - held(&part, 0.0)) / 2e-5;
    println!("{:.1} N/mm, {own:.4} kg", k * 1e-3);
    std::thread::scope(|s| for mass in [50.0, 5.0, 1.0, 0.2] { let part = &part; s.spawn(move || {
        let (sag, want) = (-(mass + own / 2.0) * G / k, paper(k, own, mass));
        let free = bounce(part, mass, 0.0, sag, 2.0);
        println!("{mass:5.2} kg: {:6.2} beats a second, paper {want:6.2}; {:5.1} % left after 2 s; rests {:.5} mm down, paper {:.5}", free.beats, 100.0 * free.left, -1e3 * free.rest, -1e3 * sag);
        // its beat is too quick for the step to follow: it may only come to rest where it should
        assert!((free.rest / sag - 1.0).abs() < 0.01 && free.left < 0.05, "{mass} kg");
    }); });
}

/// A wire whose far end is swung about a joint goes the same way in steps twice as long: what holds it may take
/// those where nothing but wires is soft.
#[test]
fn a_wire_goes_the_same_way_in_steps_twice_as_long() {
    let part = Arc::new(Straight::wire(1.5e-3, 0.14, Stuff { young: 2e8, poisson: 0.4, density: 3500.0 }).expect("a wire"));
    let middles = |h: f64| {
        let mut s = Soft::new(part.clone(), (Quat::ID, V3::ZERO), 2);
        let at = |t: f64| {
            let (q, joint) = (Quat::turn(V3::Y, 0.45 * (1.0 - (t.min(2.0) * 7.0).cos()) as f32), v3(0.055, 0.0, -0.02));
            [(Quat::ID, V3::ZERO), (q, joint + q.rot(v3(-0.03, 0.0, 0.0) - joint))]
        };
        for _ in 0..240 { s.go(&at(0.0), 1.0 / 60.0); }
        let (mut v, mut n, per) = (vec![], vec![], (1.0 / 60.0 / h).round() as usize);
        (1..=180 * per).filter_map(|i| {
            let to = at(i as f64 * h);
            s.lean(&to, h);
            s.follow(&to, h);
            (i % per == 0).then(|| { s.shape(&mut v, &mut n); v[v.len() / 2] })
        }).collect::<Vec<V3>>()
    };
    let (short, long) = (middles(STEP), middles(2.0 * STEP));
    let far = |a: &[V3], b: &[V3]| a.iter().zip(b).map(|(a, b)| (*a - *b).len()).fold(0.0, f32::max);
    let (off, swings) = (far(&short, &long), far(&short, &vec![short[179]; 180]));
    println!("{:.4} mm off at most, of {:.1} mm", off * 1e3, swings * 1e3);
    assert!(off < 5e-5 && swings > 0.01, "{off} of {swings}");
}
