//! A stretched spring pulled down across a bar: does it stop on the bar?
use softcore::fine::Measured;
use softcore::*;
fn main() {
    let (mesh, pin) = softcore_demo::spring_mesh();
    let Some(made) = Measured::read(include_bytes!("../spring.bin")) else { return };
    println!("{} points feel parts, {} pairs of turns face each other", made.feel.len(), made.facing.len());
    let bar = Mesh::lathe(&[[0.0, -0.05], [0.0045, -0.05], [0.0045, 0.05], [0.0, 0.05]], 32).moved(Quat::turn(V3::Y, std::f32::consts::PI / 2.0), V3::ZERO);
    let plate = Mesh::cuboid(v3(0.05, 0.01, 0.0005));
    let only = std::env::args().nth(1);
    for (name, stop, low) in [("round bar", bar, 0.0045f32), ("edge of a 1 mm plate", plate.moved(Quat::turn(V3::X, std::f32::consts::PI / 2.0), V3::ZERO), 0.01)] {
        for down in [0.004f32, 0.02, 0.06] {
            if only.as_ref().is_some_and(|o| *o != format!("{}{:.0}", &name[..1], down * 1e3)) { continue; }
            let mut w = World::new();
            w.damping = 0.8;
            // the spring lies along Y over the middle of the bar, which lies along X
            let along = Quat::turn(V3::X, -std::f32::consts::PI / 2.0);
            let up = V3::Z * (low + 0.0085);
            let ends = [-pin, pin].map(|y| { let mut r = Rigid::driven(up + V3::Y * y, V3::ZERO, 0.0).ghost(); r.q = along; w.add_part(r) });
            w.add_part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).shaped(&stop));
            let skin = w.add_chain(made.clone(), (along, up), ends.map(Some));
            w.chains[0].loss = 1e-5;
            let mut out = vec![];
            let mid = (0..mesh.verts.len()).min_by(|a, b| { let d = |i: usize| (mesh.verts[i] - v3(0.0, 0.0064, 0.0)).len(); d(*a).total_cmp(&d(*b)) }).unwrap_or(0);
            let (mut deep, mut ms, mut mean, mut low_end) = (0.0f32, 0.0f64, 0.0f64, 0.0f32);
            for f in 0..180 {
                let t = std::time::Instant::now();
                for i in 0..16 { let s = ((f * 16 + i) as f32 / 960.0).min(1.0); w.step(1.0 / 960.0, |r| for (e, s1) in [(0, -1.0f32), (1, 1.0)] { r[ends[e]].pos = up + V3::Y * (s1 * (pin + 0.015 * s)); }); }
                out.clear();
                w.pose(&skin, &mut out);
                let now = t.elapsed().as_secs_f64() * 1e3;
                ms = ms.max(now);
                if f > 60 { mean += now / 119.0; }
                if f == 60 { w.grab = w.handle(&skin, mid).map(|g| (g, out[mid] - V3::Z * down)); }
                for p in &out { deep = deep.max(-w.rigids[2].distance(*p).0); }
                low_end = out[mid].z;
            }
            // every turn started above it, so wherever the wire crosses over the middle it still must
            let under = mesh.tris.iter().flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])]).map(|(a, b)| (out[a as usize], out[b as usize])).filter(|(a, b)| a.y * b.y < 0.0).map(|(a, b)| { let s = a.y / (a.y - b.y); a.z + (b.z - a.z) * s }).fold(f32::INFINITY, f32::min);
            println!("lowest crossing {:.1} mm above its top; {name}, pulled {:.0} mm down: into it {:.2} mm; the pulled turn ends {:.1} mm above the bar's middle; {mean:.1} ms a frame while pulled, {ms:.1} at worst", (under - low) * 1e3, down * 1e3, deep * 1e3, low_end * 1e3);
        }
    }
}
