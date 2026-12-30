//! Yanks at the soft parts that run on the processor: how fast anything goes, and how fast it still is when all is over.
use softcore::v3;
use softcore_demo::Scene;
fn main() {
    let only = std::env::args().nth(1).unwrap_or_default();
    for (name, kind, set) in [("gripper, ball", 1, [9.0, 0.0, 0.8, 0.8]), ("gripper, block", 1, [9.0, 1.0, 0.8, 0.8]), ("gripper, vase", 1, [9.0, 2.0, 0.8, 0.8]), ("gripper, vase, soft", 1, [16.0, 2.0, 1.2, 0.2]), ("hose", 0, [620.0, 1.0, 0.0, 1.0]), ("hose, short", 0, [480.0, 4.0, 720.0, 3.0]), ("boot", 3, [60.0, 3.0, 40.0, 0.0]), ("springs", 4, [38.0, 3.0, 0.0, 0.0])] {
        if !name.contains(&only) { continue; } let mut s = Scene::new(kind, [set[0], set[1], set[2], set[3], 0.0, 0.0]); let soft = s.soft(); let mut was = s.verts.clone(); let (mut fast, mut out, mut part, mut late, mut long) = ((0.0f32, 0.0), 0.0f32, (0.0f32, 0.0), 0.0f32, 0.0f32);
        let edges: Vec<(u32, u32, f32)> = s.tris.iter().filter(|t| soft.iter().any(|r| r.contains(&(t[0] as usize)))).flat_map(|t| [(t[0], t[1]), (t[1], t[2])]).map(|(a, b)| (a, b, (s.verts[a as usize] - s.verts[b as usize]).len())).filter(|e| e.2 > 1e-3).collect();
        let began = std::time::Instant::now(); let mut slow = 0.0f64; for f in 0..480 { if began.elapsed().as_secs() > 50 { println!("  {name}: gave up at {:.1} s", f as f32 / 60.0); break; } let one = std::time::Instant::now();
            let t = f as f32 / 60.0;
            if f >= 60 && f < 360 && f % 60 == 0 { let r = &soft[(f / 60) % soft.len()]; let v = r.start + (f * 7919) % r.len(); s.world.grab = s.handle(v).map(|h| (h, s.world.held_at(h))); }
            if f % 60 == 40 { s.world.grab = None; }
            if let Some(g) = &mut s.world.grab { g.1 = v3(0.4 * (t * 9.0).sin(), 0.4 * (t * 7.0).cos(), 0.2 + 0.3 * (t * 11.0).sin()); }
            s.frame(); slow = slow.max(one.elapsed().as_secs_f64() * 1e3); let v = |i: usize| (s.verts[i] - was[i]).len() * 60.0;
            for r in &soft { for i in r.clone() { let q = v(i); if q > fast.0 { fast = (q, t); } out = out.max(s.verts[i].len()); if f > 450 { late = late.max(q); } } }
            for (a, b, l) in &edges { long = long.max((s.verts[*a as usize] - s.verts[*b as usize]).len() / l); }
            for r in s.world.rigids.iter().filter(|r| r.inv_mass > 0.0) { let q = r.vel.len(); if q > part.0 { part = (q, t); } } was.clone_from(&s.verts);
        }
        println!("{name:20} soft: fastest {:5.1} m/s at {:.1} s, out to {out:.2} m, longest edge {long:4.1} x, at the end {late:.2} m/s | loose part: fastest {:.1} m/s at {:.1} s, ends {:.2} m away | slowest frame {slow:.0} ms", fast.0, fast.1, part.0, part.1, s.world.rigids.iter().filter(|r| r.inv_mass > 0.0).map(|r| r.pos.len()).fold(0.0, f32::max));
    }
}
