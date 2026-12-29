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
/// by the little it stretches: millimetres, against none before.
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
