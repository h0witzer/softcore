//! Is it plausible? Each scene here has an answer on paper.
use softcore::*;
use std::f32::consts::PI;
const FRAME: f32 = 1.0 / 60.0;
fn run(w: &mut World, seconds: f32, sub: usize) { for _ in 0..(seconds / FRAME) as usize * sub { w.step(FRAME / sub as f32, |_| {}); } }
fn hose() -> Hose { Hose { bend: 0.02, twist: 0.015, mass_per_m: 0.15, radius: 0.006 } }

/// A hose held level at one end sags by w L⁴ / 8EI.
#[test]
fn a_held_hose_sags_as_a_beam_does() {
    let mut w = World::new(); w.damping = 6.0;
    let wall = w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).ghost());
    let len = 0.15;
    let (rod, _) = w.add_rod(&Mesh::default(), len, 24, hose(), (Quat::turn(V3::Y, PI / 2.0), V3::ZERO), [Some(wall), None], 0);
    run(&mut w, 4.0, 20);
    let (sag, want) = (-w.x[rod.x0 + rod.n].z, 0.15 * 9.81 * len.powi(4) / (8.0 * 0.02));
    println!("hose tip sag {:.3} mm, beam theory {:.3} mm; length {:.3} of {:.3} mm", sag * 1e3, want * 1e3, w.rod_length(rod) * 1e3, len * 1e3);
    assert!((sag / want - 1.0).abs() < 0.15);
    assert!((w.rod_length(rod) / len - 1.0).abs() < 0.01);
}

/// A straight hose twisted at its end stays straight until about 2 pi · 1.43 · EI / GJ (clamped
/// ends), then kicks out sideways. The ends are held at the hose's full length, so it can bow only
/// by the little it stretches: millimeters, against none before.
#[test]
fn a_twisted_hose_kicks_out_past_its_critical_twist() {
    let side = |turns: f32| {
        let mut w = World::new(); w.damping = 3.0; w.gravity = v3(0.0, 0.0, 0.0);
        let len = 0.5;
        let a = w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).ghost());
        let b = w.add_part(Rigid::driven(V3::Z * len, V3::ZERO, 0.0).ghost());
        let (rod, _) = w.add_rod(&Mesh::default(), len, 40, hose(), (Quat::ID, V3::ZERO), [Some(a), Some(b)], 0);
        w.x[rod.x0 + 20].x += 1e-4;
        let mut t = 0.0;
        for _ in 0..60 * 5 * 20 { t += FRAME / 20.0; w.step(FRAME / 20.0, |r| r[1].q = Quat::turn(V3::Z, turns * 2.0 * PI * (t / 2.0).min(1.0))); }
        w.x[rod.x0..=rod.x0 + rod.n].iter().map(|p| p.x.hypot(p.y)).fold(0.0, f32::max)
    };
    let critical = 1.43 * 0.02 / 0.015;
    let (under, over) = (side(critical * 0.85), side(critical * 1.25));
    println!("critical {critical:.2} turns; sideways {:.3} mm at 0.85 of it, {:.2} mm at 1.25", under * 1e3, over * 1e3);
    assert!(under < 0.0002 && over > 0.002);
}

/// A rubber bar hung by its top stretches by rho g L² / 2E and keeps its volume.
#[test]
fn a_hung_rubber_bar_stretches_as_much_as_it_should() {
    let mut w = World::new(); w.damping = 6.0;
    let top = w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).ghost());
    let (len, m) = (0.12, Rubber { young: 2.0e4, poisson: 0.4, density: 1100.0 });
    let bar = Mesh::cuboid(v3(0.015, 0.015, len / 2.0)).moved(Quat::ID, V3::Z * (-len / 2.0));
    let skin = w.add_rubber(&bar, 0.01, m, |p| (p.z > -1e-4).then_some(top), 0);
    run(&mut w, 4.0, 20);
    let mut p = Vec::new(); w.pose(&skin, &mut p);
    let (got, want) = (-p.iter().map(|p| p.z).fold(0.0, f32::min) - len, 1100.0 * 9.81 * len * len / (2.0 * m.young));
    println!("bar stretch {:.3} mm, theory {:.3} mm", got * 1e3, want * 1e3);
    assert!((got / want - 1.0).abs() < 0.2);
}

/// A free ball pinched between two rubber pads is held by friction, and falls without it.
#[test]
fn a_pinched_ball_is_held_by_friction_alone() {
    let drop = |friction: f32| {
        let mut w = World::new();
        let mut ball = Rigid::free(V3::ZERO, V3::ZERO, 0.02, 0.05); ball.friction = friction;
        let ball = w.add_part(ball);
        for s in [-1.0f32, 1.0] {
            let jaw = w.add_part(Rigid::driven(v3(s * 0.045, 0.0, 0.0), V3::ZERO, 0.0).ghost());
            w.add_rubber(&Mesh::cuboid(v3(0.01, 0.015, 0.015)).moved(Quat::ID, v3(s * 0.032, 0.0, 0.0)), 0.005, Rubber { young: 3e5, poisson: 0.45, density: 1100.0 }, move |p| (p.x * s > 0.0419).then_some(jaw), 0);
        }
        let mut t = 0.0f32;
        for _ in 0..60 * 2 * 40 { let h = FRAME / 40.0; t += h; w.gravity.z = if t > 0.5 { -9.81 } else { 0.0 };
            w.step(h, |r| for (k, s) in [(1, -1.0f32), (2, 1.0)] { r[k].pos.x = s * (0.045 - 0.006 * (t / 0.4).min(1.0)); });
            if std::env::var("TRACE").is_ok() && ((t * 2400.0) as i32) % 480 == 0 { println!("t {t:.2} ball {:?} pressed {:.2} N spin {:?}", w.rigids[ball].pos, w.pressed[ball], w.rigids[ball].spin); } }
        w.rigids[ball].pos.z
    };
    let (held, slick) = (drop(0.8), drop(0.0));
    println!("ball after 1.5 s: {:.2} mm with friction, {:.0} mm without", held * 1e3, slick * 1e3);
    assert!(held > -0.004 && slick < -0.05);
}

/// A small spring pulled hard down onto the 1 mm edge of a plate: the wire may not get past it, nor
/// deep into it, and it comes to rest there.
#[test]
fn a_pulled_spring_stays_on_its_side_of_a_thin_edge() {
    use softcore::fine::{Fine, P3};
    let wire = 0.8e-3f64;
    let (mesh, pin) = Mesh::spring(wire as f32, 0.006, 0.0011, 14, 8);
    let mut normals = vec![];
    Mesh::normals(&mesh.verts, &mesh.tris, &mut normals);
    let p = |v: &V3| [v.x as f64, v.y as f64, v.z as f64];
    let skin: Vec<(P3, P3)> = mesh.verts.iter().zip(&normals).map(|(v, n)| (p(v), p(n))).collect();
    let top = pin as f64 + wire / 2.0;
    let near = |p: P3, z: f64| p[0].powi(2) + p[1].powi(2) + (p[2] - z).powi(2) < (1.3 * wire).powi(2);
    let made = Fine::new(&mesh, 0.27e-3, 200e9, 0.3, 7850.0, |p| if near(p, -top) { 1 } else if near(p, top) { 2 } else { 0 }).measure(12, &skin);
    let mut w = World::new();
    // the spring lies along Y, 2 mm clear of the edge, which lies along X
    let (along, up, edge) = (Quat::turn(V3::X, -std::f32::consts::FRAC_PI_2), V3::Z * 0.0185, 0.01f32);
    let ends = [-pin, pin].map(|y| { let mut r = Rigid::driven(up + V3::Y * y, V3::ZERO, 0.0).ghost(); r.q = along; w.add_part(r) });
    let plate = w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).shaped(&Mesh::cuboid(v3(0.05, 0.0005, edge))));
    let chain = w.add_chain(made, (along, up), ends.map(Some));
    let low = (0..mesh.verts.len()).min_by(|a, b| { let d = |i: usize| (mesh.verts[i] - v3(0.0, 0.0064, 0.0)).len(); d(*a).total_cmp(&d(*b)) }).unwrap();
    let mut out = vec![];
    let mut deep = 0.0f32;
    for f in 0..90 {
        for i in 0..16 { let s = ((f * 16 + i) as f32 / 480.0).min(1.0); w.step(1.0 / 960.0, |r| for (e, side) in [(0, -1.0f32), (1, 1.0)] { r[ends[e]].pos = up + V3::Y * (side * (pin + 0.006 * s)); }); }
        out.clear();
        w.pose(&chain, &mut out);
        if f == 30 { w.grab = w.handle(&chain, low).map(|g| (g, out[low] - V3::Z * 0.04)); }
        for p in &out { deep = deep.max(-w.rigids[plate].distance(*p).0); }
    }
    // the wire crosses over the plate once a turn, and must still do so above it
    let under = mesh.tris.iter().flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])]).map(|(a, b)| (out[a as usize], out[b as usize])).filter(|(a, b)| a.y * b.y < 0.0).map(|(a, b)| a.z + (b.z - a.z) * a.y / (a.y - b.y)).fold(f32::INFINITY, f32::min);
    println!("into the plate {:.2} mm at most; the wire crosses {:.2} mm above its edge; moving {:.0} mm/s", deep * 1e3, (under - edge) * 1e3, w.chains[0].speed() * 1e3);
    assert!(deep < 0.25e-3 && under > edge - 0.1e-3 && under < edge + 5e-3 && w.chains[0].speed() < 0.05);
}

/// A rubber bar held at both ends comes after a hand that pulls it aside, wherever the hand has it
/// and however far it goes, and is back where it was once let go.
#[test]
fn a_part_pulled_by_hand_comes_along_and_goes_back() {
    use softcore::part::{Soft, Straight, Stuff};
    let bar = Mesh::cuboid(v3(0.05, 0.006, 0.006));
    let end = |x: f32| -> Vec<u32> { (0..bar.tris.len() as u32).filter(|t| bar.tris[*t as usize].iter().all(|i| (bar.verts[*i as usize].x - x).abs() < 1e-6)).collect() };
    let part = Straight::measure(&bar, Stuff { young: 3e6, poisson: 0.45, density: 1100.0 }, &[end(-0.05), end(0.05)], 3000.0).expect("a bar held at both ends");
    let at = [(Quat::ID, V3::ZERO); 2];
    let mut s = Soft::new(std::sync::Arc::new(part), at[0], 2);
    let look = |s: &Soft| { let (mut v, mut n) = (vec![], vec![]); s.shape(&mut v, &mut n); v };
    let settle = |s: &mut Soft| (0..900).any(|_| !s.go(&at, FRAME));
    assert!(settle(&mut s));
    let still = look(&s);
    let off = |v: &[V3]| v.iter().zip(&still).map(|(a, b)| (*a - *b).len()).fold(0.0, |a: f32, b| if b.is_nan() { b } else { a.max(b) });
    let near = |x: f32| (0..still.len()).min_by(|a, b| (still[*a].x - x).abs().total_cmp(&(still[*b].x - x).abs())).unwrap_or(0);
    for (x, far, least, most) in [(0.0, 0.01, 0.007, 0.0105), (0.0, 0.5, 0.012, 0.05), (-0.045, 0.5, 0.0005, 0.02), (0.045, 0.5, 0.0005, 0.02)] {
        let v = near(x);
        for _ in 0..60 { s.pull(Some((v, still[v] + V3::Y * far))); s.go(&at, FRAME); }
        let came = (look(&s)[v] - still[v]).y;
        println!("pulled at {:.0} mm by {:.0} mm: came {:.1} mm, no point farther than {:.1}", x * 1e3, far * 1e3, came * 1e3, off(&look(&s)) * 1e3);
        assert!(came > least && off(&look(&s)) < most, "{came}");
        s.pull(None);
        assert!(settle(&mut s) && off(&look(&s)) < 2e-4, "{}", off(&look(&s)));
    }
}

/// A steel-stiff spring that weighs no more than plastic, as one with a stiffness typed in and no material
/// chosen, comes to rest stretched between its two pins as a steel one does, and does not tremble there for good.
#[test]
fn a_light_stiff_spring_comes_to_rest() {
    use softcore::part::{Soft, Straight, Stuff};
    let wire = 1.8e-3;
    let (mesh, pin) = Mesh::spring(wire, 0.0063, 0.00262, 39, 8);
    let end = |z: f32| -> Vec<u32> { (0..mesh.tris.len() as u32).filter(|t| mesh.tris[*t as usize].iter().all(|i| (mesh.verts[*i as usize] - V3::Z * z).len() < 1.6 * wire)).collect() };
    let top = pin + wire / 2.0;
    for density in [7850.0, 1290.0, 1000.0] {
        let part = Straight::measure(&mesh, Stuff { young: 205e9, poisson: 0.29, density }, &[end(-top), end(top)], 6000.0).expect("a spring held at both ends");
        let to = [(Quat::ID, V3::ZERO), (Quat::ID, V3::Z * 0.047)];
        let mut s = Soft::new(std::sync::Arc::new(part), to[0], 2);
        let slept = (0..300).find(|_| !s.go(&to, FRAME));
        println!("{density} kg/m3: at rest after {slept:?} frames, {:.4} m/s", s.speed());
        assert!(slept.is_some(), "still {} m/s after 5 s", s.speed());
    }
}

/// A round wire known by its diameter is as stiff as a beam on paper: pushed aside, pulled, and bent to an
/// arc, where its middle lies on the arc too.
#[test]
fn a_wire_known_by_its_diameter_is_a_beam() {
    use softcore::part::{Soft, Straight, Stuff};
    let (thick, long, young, density) = (1.3e-3f32, 0.025f32, 20e6, 2000.0);
    let part = std::sync::Arc::new(Straight::wire(thick, long, Stuff { young, poisson: 0.45, density }).unwrap());
    let still = |to: &[(Quat, V3)]| { let mut s = Soft::new(part.clone(), to[0], 2); for _ in 0..600 { if !s.go(to, FRAME) && !s.behind(to) { break; } } s };
    let area = PI as f64 * (thick as f64).powi(2) / 4.0;
    let across = area * (thick as f64).powi(2) / 16.0;
    let by = |x: f32, y: f32| still(&[(Quat::ID, V3::ZERO), (Quat::ID, v3(x, y, 0.0))]).force();
    let aside = by(0.0, 0.1e-3).y as f64 / (12.0 * young * across * 0.1e-3 / (long as f64).powi(3));
    let pulled = by(0.02e-3, 0.0).x as f64 / (young * area * 0.02e-3 / long as f64);
    // bent up to an arc of a third of a turn, its far end where that arc ends
    let a = 2.0 * PI / 3.0; let r = long / a;
    let q = Quat::turn(V3::Y, -a);
    let s = still(&[(Quat::ID, V3::ZERO), (q, v3(r * a.sin(), 0.0, r * (1.0 - a.cos())) - q.rot(V3::X * long))]);
    let (mut v, mut n) = (vec![], vec![]);
    s.shape(&mut v, &mut n);
    // its skin is half its thickness from the arc, everywhere
    let off = v.iter().map(|p| { let d = (p.x * p.x + (r - p.z).powi(2)).sqrt() - r; ((d * d + p.y * p.y).sqrt() - 0.5 * thick).max(0.0) }).fold(0.0, f32::max);
    println!("pushed aside {aside:.3} of paper, pulled {pulled:.3}; bent to an arc of {:.1} mm, {:.3} mm off it at most", r * 1e3, off * 1e3);
    assert!((aside - 1.0).abs() < 0.02 && (pulled - 1.0).abs() < 0.01 && off < 0.05e-3);
}

/// A wire that leaves one hold upward and comes down into the other stands up between them, however uneven
/// the steps are and whichever way rounding has its half turn: it is never wound up on the way there.
#[test]
fn a_wire_that_comes_straight_back_is_not_wound_up() {
    use softcore::part::{Soft, Straight, Stuff};
    let half = std::f32::consts::FRAC_1_SQRT_2;
    let part = std::sync::Arc::new(Straight::wire(0.002, 0.08, Stuff { young: 30e6, poisson: 0.45, density: 1000.0 }).unwrap());
    for seed in 1..=60u64 {
        let mut x = seed.wrapping_mul(0x9e3779b97f4a7c15);
        let mut any = move || { x ^= x << 13; x ^= x >> 7; x ^= x << 17; (x >> 40) as f32 / (1u64 << 24) as f32 };
        let down = Quat { v: v3(1e-7 * (any() - 0.5), half, 0.0), w: half }.unit();
        let to = [(Quat { v: v3(0.0, -half, 0.0), w: half }, v3(0.0, 0.0, 0.0)), (down, v3(0.05, 0.0, 0.0) - down.rot(v3(0.08, 0.0, 0.0)))];
        let mut soft = Soft::new(part.clone(), to[0], 2);
        soft.bow(v3(0.0, 0.0, 1.0));
        let mut fast = 0.0f64;
        for _ in 0..1500 {
            if !soft.go(&to, 1.0 / 120.0 + any() / 40.0) && !soft.behind(&to) { break; }
            fast = fast.max(soft.speed());
        }
        let (mut verts, mut normals) = (vec![], vec![]);
        soft.shape(&mut verts, &mut normals);
        let (top, aside) = verts.iter().fold((0.0f32, 0.0f32), |(t, a), p| (t.max(p.z), a.max(p.y.abs())));
        assert!(top > 0.025 && aside < 0.002 && fast < 5.0, "{seed}: {:.0} mm high, {:.0} mm aside, {fast:.1} m/s on the way", top * 1e3, aside * 1e3);
    }
}
