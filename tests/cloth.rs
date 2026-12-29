//! Cloth against the answers on paper and the tests a fabric laboratory runs.
use softcore::cloth::ASH;
use softcore::*;
use std::f32::consts::PI;
const FRAME: f32 = 1.0 / 60.0;
fn run(w: &mut World, seconds: f32, sub: usize) { for _ in 0..(seconds / FRAME) as usize * sub { w.step(FRAME / sub as f32, |_| {}); } }
/// A flat rectangle, its corner at `at`.
fn sheet(at: V3, x: f32, y: f32) -> Mesh { Mesh { verts: vec![at, at + V3::X * x, at + V3::X * x + V3::Y * y, at + V3::Y * y], tris: vec![[0, 1, 2], [0, 2, 3]] } }
fn disc(r: f32, z: f32) -> Mesh {
    let mut m = Mesh { verts: vec![v3(0.0, 0.0, z)], tris: vec![] };
    for k in 0..96 { let a = k as f32 / 96.0 * 2.0 * PI; m.verts.push(v3(r * a.cos(), r * a.sin(), z)); m.tris.push([0, 1 + k, 1 + (k + 1) % 96]); }
    m
}

/// Peirce's cantilever test (ASTM D1388): a strip pushed out over an edge droops by an angle that
/// gives its bending stiffness back.
#[test]
fn a_strip_over_an_edge_gives_its_bending_stiffness_back() {
    for (name, f, long) in [("silk", Fabric::SILK, 0.03), ("cotton", Fabric::COTTON, 0.036), ("canvas", Fabric::CANVAS, 0.054)] {
        for size in [0.003, 0.006] {
            let mut w = World::new(); w.damping = 8.0;
            let wall = w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).ghost());
            w.add_cloth(&sheet(v3(-0.012, 0.0, 0.0), long + 0.012, 0.024), V3::X, size, f, &[], |p| (p.x < 1e-4).then_some(wall));
            run(&mut w, 3.0, 12);
            let c = &w.cloths[0];
            let tip = c.x.iter().fold(V3::ZERO, |a, p| if p.x + p.z.abs() > a.x + a.z.abs() { *p } else { a });
            let angle = (-tip.z / tip.x).atan();
            let c3 = long.powi(3) * (angle / 2.0).cos() / (8.0 * angle.tan());
            let got = c3 * f.weight * 9.81;
            println!("{name}, grid {:.0} mm: droops {:.0} degrees, bending stiffness {:.2e} N m, asked for {:.2e}", size * 1e3, angle * 180.0 / PI, got, f.bend[0]);
            assert!((got / f.bend[0] - 1.0).abs() < 0.3, "{name}");
        }
    }
}

/// A canvas curtain hung by its top edge hardly stretches, however many points it has.
#[test]
fn a_hung_curtain_does_not_stretch() {
    let mut w = World::new(); w.damping = 3.0;
    let rail = w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).ghost());
    // laid flat, held along one side, then let fall
    w.add_cloth(&sheet(V3::ZERO, 0.6, 0.12), V3::X, 0.006, Fabric::COTTON, &[], |p| (p.x < 1e-4).then_some(rail));
    let mut most = 0.0f32;
    for _ in 0..60 * 4 { for _ in 0..12 { w.step(FRAME / 12.0, |_| {}); } most = most.max(w.cloths[0].strain()); }
    let low = w.cloths[0].x.iter().map(|p| p.z).fold(0.0, f32::min);
    println!("hangs {:.1} mm of 600; stretched {:.2} % at most as it fell, {:.3} % at rest; moving {:.1} mm/s", -low * 1e3, most * 100.0, w.cloths[0].strain() * 100.0, w.cloths[0].speed() * 1e3);
    assert!((-low - 0.6).abs() < 0.003 && most < 0.03);
}

/// An ash batten sewn to nothing much, clamped at one end, sags as a beam does.
#[test]
fn a_wooden_batten_sags_as_a_beam_does() {
    let mut w = World::new(); w.damping = 6.0;
    let wall = w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).ghost());
    let (long, wide, thick, clamp) = (0.62, 0.006, 0.002, 0.02);
    let light = Fabric { weight: 0.001, ..Fabric::SILK };
    let b = Batten { from: v3(0.0, 0.01, 0.0), to: v3(long, 0.01, 0.0), wide, thick, young: ASH.0, density: ASH.1, clamp: Some((wall, clamp)) };
    w.add_cloth(&sheet(V3::ZERO, long, 0.02), V3::X, 0.01, light, &[b], |_| None);
    run(&mut w, 6.0, 12);
    let c = &w.cloths[0];
    let tip = *c.batten(0).last().unwrap() as usize;
    let (ei, q, l) = (ASH.0 * wide * thick.powi(3) / 12.0, (ASH.1 * wide * thick + 0.001 * 0.02) * 9.81, long - clamp);
    let want = q * l.powi(4) / (8.0 * ei);
    println!("batten tip sags {:.2} mm, beam theory {:.2} mm; moving {:.2} mm/s", -c.x[tip].z * 1e3, want * 1e3, c.speed() * 1e3);
    assert!((-c.x[tip].z / want - 1.0).abs() < 0.08);
}

/// The drape test (Cusick): a round piece 30 cm across on a disc of 18 cm. How much of the ring
/// round the disc its shadow still covers: about 30 % for a limp rayon, 90 % for a starched cotton.
/// The fabrics here are no particular cloth, so there is no exact answer to hold them to. What is
/// held to is that a stiffer fabric covers more, and that the 12 steps a frame that run live give
/// what 48 do.
#[test]
fn drapes_as_fabrics_do_on_the_drape_tester() {
    let drape = |name: &str, f: Fabric, steps: usize| {
        let mut w = World::new(); w.damping = 1.5;
        let table = Mesh::lathe(&[[0.0, -0.02], [0.09, -0.02], [0.09, 0.0], [0.0, 0.0]], 96);
        w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).shaped(&table));
        w.add_cloth(&disc(0.15, 0.003), v3(1.0, 0.0, 0.0), 0.006, f, &[], |_| None);
        run(&mut w, 5.0, steps);
        let c = &w.cloths[0];
        // its shadow, by small squares
        let mut seen = std::collections::HashSet::new();
        for t in &c.tris { let p = t.map(|i| c.x[i as usize]); for a in 0..=8 { for b in 0..=8 - a { let q = p[0] + (p[1] - p[0]) * (a as f32 / 8.0) + (p[2] - p[0]) * (b as f32 / 8.0); seen.insert([(q.x * 500.0).floor() as i32, (q.y * 500.0).floor() as i32]); } } }
        let share = (seen.len() as f32 / 250000.0 - PI * 0.0081) / (PI * (0.0225 - 0.0081));
        // folds: how often the rim's height crosses its middle, two a fold
        let mut rim: Vec<(f32, f32)> = c.x.iter().zip(&c.flat).filter(|(_, q)| ((q[0] - 0.0).hypot(q[1])) > 0.1492).map(|(p, q)| (q[1].atan2(q[0]), p.x.hypot(p.y))).collect();
        rim.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mid = rim.iter().map(|r| r.1).sum::<f32>() / rim.len() as f32;
        let folds = (0..rim.len()).filter(|k| (rim[*k].1 > mid) != (rim[(k + 1) % rim.len()].1 > mid)).count() / 2;
        println!("{name}, {steps} steps a frame: drape {:.0} %, {folds} folds, {} points, {} crossings, moving {:.1} mm/s", share * 100.0, c.x.len(), c.crossings(), c.speed() * 1e3);
        assert_eq!(c.crossings(), 0, "{name}");
        share
    };
    let all: Vec<[f32; 2]> = std::thread::scope(|s| {
        let some: Vec<_> = [("silk", Fabric::SILK), ("cotton", Fabric::COTTON), ("canvas", Fabric::CANVAS)].into_iter().map(|(n, f)| s.spawn(move || [12, 48].map(|k| drape(n, f, k)))).collect();
        some.into_iter().map(|t| t.join().unwrap()).collect()
    });
    for [live, fine] in &all { assert!((live - fine).abs() < 0.08); }
    assert!(all[0][0] < all[1][0] && all[1][0] < all[2][0]);
}

/// Nothing passes through itself or the ball in any frame: a sheet of silk let fall on a ball, and
/// one whipped about by the wind.
#[test]
fn silk_never_passes_through_itself() {
    let mut w = World::new(); w.damping = 0.4;
    w.add_part(Rigid::driven(v3(0.0, 0.0, -0.05), v3(2.0, 2.0, 0.05), 0.0));
    w.add_part(Rigid::driven(v3(0.0, 0.0, 0.15), V3::ZERO, 0.0).shaped(&Mesh::rounded(V3::ZERO, 0.05, 24)));
    w.add_cloth(&sheet(v3(-0.14, -0.16, 0.24), 0.3, 0.3), V3::X, 0.0065, Fabric::SILK, &[], |_| None);
    let mut hung = World::new(); hung.damping = 0.4;
    let rail = hung.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).ghost());
    hung.add_cloth(&sheet(V3::ZERO, 0.3, 0.3), V3::X, 0.0065, Fabric::SILK, &[], |p| (p.x < 1e-4 && (p.y - 0.15).abs() > 0.138).then_some(rail));
    std::thread::scope(|s| { for (name, w) in [("on a ball", &mut w), ("in the wind", &mut hung)] { s.spawn(move || {
        for f in 0..150 {
            if name == "in the wind" { w.wind = v3(-4.0 * (1.0 + 0.4 * (f as f32 * 0.05).sin()), 1.0, 0.0); }
            for _ in 0..12 { w.step(FRAME / 12.0, |_| {}); }
            assert_eq!(w.cloths[0].crossings(), 0, "{name}, frame {f}");
        }
        println!("{name}: 150 frames, nothing crossed");
    }); } });
}
