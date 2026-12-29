//! The boot run live: small loads against what was measured, a big bend, and the time a frame takes.
use softcore::fine::{Fine, Measured, P3};
use softcore::*;
use std::time::Instant;

fn main() {
    let mesh = Mesh::bellows(10.5e-3, 1.6e-3, 2.5e-3, 8, 1.4e-3, 5e-3, 72);
    let kept = std::path::Path::new("target/boot.bin");
    let made = match std::fs::read(kept).ok().and_then(|b| Measured::read(&b)) {
        Some(m) if std::env::args().nth(1).is_none_or(|a| a == "rough") && m.verts.len() == mesh.verts.len() => m,
        _ => {
            let t = Instant::now();
            let count = std::env::args().nth(1).and_then(|a| a.parse().ok()).unwrap_or(60000.0);
            let mut normals = vec![];
            Mesh::normals(&mesh.verts, &mesh.tris, &mut normals);
            let p = |v: &V3| [v.x as f64, v.y as f64, v.z as f64];
            let skin: Vec<(P3, P3)> = mesh.verts.iter().zip(&normals).map(|(v, n)| (p(v), p(n))).collect();
            let m = Fine::new(&mesh, Fine::size_for(&mesh, count), 2.5e6, 0.45, 1100.0, |p| if p[2] < 4e-3 { 1 } else if p[2] > 57.2e-3 { 2 } else { 0 }).measure(36, &skin);
            println!("measured in {:.1} s: {} cubes, {} rounds, {} vertices, {} KB", t.elapsed().as_secs_f64(), m.cubes, m.rounds, m.verts.len(), m.save().len() / 1024);
            let _ = std::fs::write(kept, m.save());
            m
        }
    };
    let far = v3(0.0, 0.0, 31.6e-3);
    let mut w = World::new();
    w.gravity = V3::ZERO;
    w.damping = 3.0;
    let low = w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).ghost());
    let top = w.add_part(Rigid::driven(far, V3::ZERO, 0.0).ghost());
    let skin = w.add_chain(made, (Quat::ID, V3::ZERO), [Some(low), Some(top)]);
    let mut out = vec![];
    w.pose(&skin, &mut out);
    let most = out.iter().zip(&mesh.verts).map(|(a, b)| (*a - *b).len()).fold(0.0, f32::max);
    println!("at rest the mesh is where it was drawn, within {:.4} mm", most * 1e3);
    if std::env::args().nth(1).as_deref() == Some("rough") { return rough(w, skin, &mesh, top, far); }
    // (name, move of the far part, turn about its middle)
    for (name, by, q) in [
        ("stretched 0.1 mm", V3::Z * 1e-4, Quat::ID), ("stretched 10 mm", V3::Z * 1e-2, Quat::ID), ("squashed 10 mm", V3::Z * -1e-2, Quat::ID),
        ("moved aside 0.1 mm", V3::X * 1e-4, Quat::ID), ("moved aside 10 mm", V3::X * 1e-2, Quat::ID),
        ("bent 1", V3::ZERO, Quat::turn(V3::Y, 1f32.to_radians())), ("bent 30", V3::ZERO, Quat::turn(V3::Y, 30f32.to_radians())), ("bent 60", V3::ZERO, Quat::turn(V3::Y, 60f32.to_radians())), ("bent 70", V3::ZERO, Quat::turn(V3::Y, 70f32.to_radians())), ("bent 90", V3::ZERO, Quat::turn(V3::Y, 90f32.to_radians())),
        ("twisted 20", V3::ZERO, Quat::turn(V3::Z, 20f32.to_radians())),
    ] {
        let t = Instant::now();
        for i in 0..960 { let s = (i as f32 / 480.0).min(1.0); w.step(1.0 / 480.0, |r| { r[top].pos = far + by * s; r[top].q = Quat::ID.blend(q, s); }); }
        let ms = t.elapsed().as_secs_f64() * 1e3 / 120.0;
        let c = &w.chains[0];
        let (at, f, m) = c.carried(c.frames() - 2);
        let speed = c.speed();
        out.clear();
        w.pose(&skin, &mut out);
        let wide = out.iter().map(|p| v3(p.x, p.y, 0.0).len()).fold(0.0, f32::max);
        // neighbouring folds: the room left between their walls, the smallest all round
        let ring = mesh.verts.len() / 72;
        let room = (0..72).flat_map(|s| (0..7).map(move |f| (s, f))).map(|(s, f)| {
            let p = |fold: usize, k: usize| out[s * ring + 11 + 14 * fold + k];
            let along = (p(f + 1, 3) - p(f, 3)).unit();
            (0..3).map(|k| (p(f + 1, k) - p(f, 6 - k)).dot(along)).fold(f32::INFINITY, f32::min)
        }).fold(f32::INFINITY, f32::min);
        println!("{name}: room between folds {:.2} mm; force {:.3} {:.3} {:.3} N, moment {:.4} {:.4} {:.4} N·m at z {:.1}; still moving {:.5} mm/s; {ms:.2} ms a frame; widest {:.1} mm", room * 1e3, f[0], f[1], f[2], m[0], m[1], m[2], at[2] * 1e3, speed * 1e3, wide * 1e3);
    }
}

/// Pulled about hard and flung, then let go: does it come back, and how does it ring?
fn rough(mut w: World, skin: Skin, mesh: &Mesh, top: usize, far: V3) {
    let (long, mut out) = (mesh.bounds().1.z, vec![]);
    let mid = (0..mesh.verts.len()).min_by(|a, b| { let d = |i: usize| (mesh.verts[i] - v3(0.0165, 0.0, long / 2.0)).len(); d(*a).total_cmp(&d(*b)) }).unwrap_or(0);
    let mut worst: f32 = 0.0;
    for f in 0..1800 {
        let t = f as f32 / 60.0;
        if f % 60 == 0 { w.grab = w.handle(&skin, (f * 7919) % mesh.verts.len()).map(|g| (g, V3::ZERO)); }
        if let Some(g) = &mut w.grab { g.1 = v3(0.2 * (t * 9.0).sin(), 0.2 * (t * 13.0).cos(), 0.03 + 0.2 * (t * 7.0).sin()); }
        // the lever flung from side to side three times a second, and pulled in and out
        let q = Quat::turn(v3((t * 0.7).sin(), (t * 0.7).cos(), 0.0), 1.2 * (t * 18.0).sin());
        for _ in 0..8 { w.step(1.0 / 480.0, |r| { r[top].pos = far + V3::Z * (0.008 * (t * 23.0).sin()); r[top].q = q; }); }
        out.clear();
        w.pose(&skin, &mut out);
        worst = out.iter().map(|p| (*p - far).len()).fold(worst, f32::max);
    }
    println!("30 s of rough handling: farthest any point got from the joint {:.0} mm", worst * 1e3);
    w.grab = None;
    for _ in 0..960 { w.step(1.0 / 480.0, |r| { r[top].pos = far; r[top].q = Quat::ID; }); }
    out.clear();
    w.pose(&skin, &mut out);
    println!("2 s after letting go: off its drawn shape by {:.4} mm at most", out.iter().zip(&mesh.verts).map(|(a, b)| (*a - *b).len()).fold(0.0, f32::max) * 1e3);
    for steps in [8, 16, 32] {
        w.grab = w.handle(&skin, mid).map(|g| (g, mesh.verts[mid] + V3::X * 0.02));
        let h = 1.0 / 60.0 / steps as f32;
        for _ in 0..60 * steps { w.step(h, |_| {}); }
        w.grab = None;
        let mut seen = vec![];
        for _ in 0..12 { for _ in 0..4 { for _ in 0..steps / 8 { w.step(h, |_| {}); } out.clear(); w.pose(&skin, &mut out); seen.push(((out[mid].x - mesh.verts[mid].x) * 1e4).round() / 10.0); } }
        println!("plucked, {steps} steps a frame, sideways in mm every 2 or 4 ms: {seen:?}");
    }
}
