//! A steel lamp spring run live: its pull against the spring formula, and how it rings.
use softcore::fine::{Fine, Measured, P3};
use softcore::*;
use std::time::Instant;

fn measured(mesh: &Mesh, pin: f32, wire: f64, size: f64, pieces: usize) -> Measured {
    let mut normals = vec![];
    Mesh::normals(&mesh.verts, &mesh.tris, &mut normals);
    let p = |v: &V3| [v.x as f64, v.y as f64, v.z as f64];
    let skin: Vec<(P3, P3)> = mesh.verts.iter().zip(&normals).map(|(v, n)| (p(v), p(n))).collect();
    let top = pin as f64 + wire / 2.0;
    let near = |p: P3, z: f64| p[0].powi(2) + p[1].powi(2) + (p[2] - z).powi(2) < (1.3 * wire).powi(2);
    Fine::new(mesh, size, 200e9, 0.3, 7850.0, |p| if near(p, -top) { 1 } else if near(p, top) { 2 } else { 0 }).measure(pieces, &skin)
}
fn main() {
    let (d, r, n) = (0.8e-3f64, 6e-3f64, 60usize);
    let (mesh, pin) = Mesh::spring(d as f32, r as f32, 1.1e-3, n, 8);
    let arg = |i: usize, or: f64| std::env::args().nth(i).and_then(|a| a.parse().ok()).unwrap_or(or);
    let t = Instant::now();
    let made = measured(&mesh, pin, d, arg(1, 0.27) * 1e-3, arg(2, 80.0) as usize);
    let mass: f64 = made.mass.iter().sum();
    let k = 200e9 / 2.6 * d.powi(4) / (8.0 * (2.0 * r).powi(3) * n as f64);
    println!("{} cubes, {} slices, measured in {:.1} s; {:.1} mm between pins, {:.2} g, {} pairs of turns facing", made.cubes, made.mid.len(), t.elapsed().as_secs_f64(), pin * 2e3, mass * 1e3, made.facing.len());
    for steps in [16, 32] {
        let mut w = World::new();
        w.gravity = V3::ZERO;
        w.damping = 0.5;
        let ends = [-pin, pin].map(|z| w.add_part(Rigid::driven(V3::Z * z, V3::ZERO, 0.0).ghost()));
        let skin = w.add_chain(made.clone(), (Quat::ID, V3::ZERO), ends.map(Some));
        w.chains[0].loss = 1e-5;
        let h = 1.0 / 60.0 / steps as f32;
        for by in [0.005f32, 0.04] {
            let from = w.rigids[ends[1]].pos.z - pin;
            let t = Instant::now();
            let count = 60 * steps;
            for i in 0..count { let s = (i as f32 / count as f32 * 2.0).min(1.0); let s = s * s * (3.0 - 2.0 * s); w.step(h, |r| r[ends[1]].pos.z = pin + from + (by - from) * s); }
            let ms = t.elapsed().as_secs_f64() * 1e3 / 60.0;
            // the pull, over a while: it rings
            let mut pull = 0.0;
            for _ in 0..count { w.step(h, |_| {}); pull += w.chains[0].carried(w.chains[0].frames() / 2).1[2] / count as f64; }
            println!("{steps} steps a frame, pulled {:.0} mm: {pull:.3} N, formula {:.3}; {ms:.2} ms a frame", by * 1e3, k * by as f64);
        }
        // plucked sideways at the middle while 40 mm long: a string under its own pull
        let mid = (0..mesh.verts.len()).min_by(|a, b| { let d = |i: usize| (mesh.verts[i] - v3(r as f32, 0.0, 0.0)).len(); d(*a).total_cmp(&d(*b)) }).unwrap_or(0);
        let mut out = vec![];
        w.pose(&skin, &mut out);
        let rest = out[mid].x;
        w.grab = w.handle(&skin, mid).map(|g| (g, out[mid] + V3::X * 0.03));
        for _ in 0..30 * steps { w.step(h, |_| {}); }
        out.clear(); w.pose(&skin, &mut out);
        let far = out[mid].x - rest;
        w.grab = None;
        let (mut seen, mut cross, mut was) = (vec![], vec![], far);
        for i in 0..60 * steps {
            w.step(h, |_| {});
            out.clear(); w.pose(&skin, &mut out);
            let x = out[mid].x - rest;
            if was < 0.0 && x >= 0.0 { cross.push(i as f32 * h); }
            was = x;
            seen.push(x);
        }
        let most = |from: usize| seen[from..from + 6 * steps].iter().fold(0.0f32, |a, b| a.max(b.abs())) * 1e3;
        let hz = (cross.len() as f32 - 1.0) / (cross.last().unwrap_or(&1.0) - cross.first().unwrap_or(&0.0));
        let paper = (k * 0.04 * (2.0 * pin as f64 + 0.04) / mass).sqrt() / (2.0 * (2.0 * pin as f64 + 0.04));
        println!("  plucked {:.1} mm aside: {hz:.1} beats a second, a string's {paper:.1}; swings {:.1} mm at first, {:.1} after half a second, {:.1} after 0.9 s", far * 1e3, most(0), most(30 * steps), most(54 * steps));
    }
}
