//! Handles the page's cloth the way people do, and worse: rough <which cases, by a piece of their name>. For each case it says
//! how far any thread was stretched, how fast any point went, and how far out any point got.
use softcore::{cloth, v3, V3};
use softcore_demo::{live, Scene};
use softcore_gpu::*;

/// What a hand does: from when to when it holds the point that is nearest to a place at that moment, and where it goes.
#[derive(Clone, Copy)]
struct Pull { from: f32, to: f32, near: V3, way: fn(f32) -> V3 }
/// At this time the slider jumps there.
type Turn = (f32, usize, f32);
const HAND: f32 = 3.0;

fn run(name: &str, kind: u32, set: [f32; 4], seconds: f32, pulls: &[Pull], turns: &[Turn], d: &wgpu::Device, q: &wgpu::Queue) {
    let mut s = Scene::new(kind, [set[0], set[1], set[2], set[3], 0.0, 0.0]);
    let l = s.live.as_mut().unwrap(); l.lay.parts.push(Part::default()); let hand = l.lay.parts.len() as u32 - 1; let mut lay = l.lay.clone(); lay.parts[hand as usize] = Part::default();
    let mut given = l.set; if let Ok(v) = std::env::var("PASSES") { given.passes = v.parse().unwrap(); } if let Ok(v) = std::env::var("LOSS") { given.loss = v.parse().unwrap(); }
    let grip = std::env::var("GRIP").map_or(live::GRIP, |v| v.parse().unwrap());
    let mut g = Solver::new(d, q, &lay, NET, given); let bound: Vec<u32> = lay.held.iter().map(|h| h.0).collect();
    let v = |p: P| { let p = down(p); v3(p[0], p[1], p[2]) }; let u = |p: V3| up([p.x, p.y, p.z]);
    let edges: Vec<(u32, u32, f32)> = lay.joined.iter().map(|j| (j[0], j[1], (v(lay.x[j[0] as usize]) - v(lay.x[j[1] as usize])).len())).collect();
    // the fabric starts bent a little, so its flat lengths come from the cloth itself
    let flat = |s: &Scene, i: u32| -> Option<[f32; 2]> { let l = s.live.as_ref().unwrap(); l.laid.iter().zip(&s.world.cloths).find_map(|(l, c)| l.cloth.contains(&i).then(|| c.flat[(i - l.cloth.start) as usize])) };
    let edges: Vec<(u32, u32, f32)> = edges.into_iter().map(|(a, b, long)| match (flat(&s, a), flat(&s, b)) { (Some(p), Some(q)) => (a, b, (p[0] - q[0]).hypot(p[1] - q[1])), _ => (a, b, long) }).collect();
    let mut was = lay.x.clone(); let (mut stretch, mut fast, mut out, mut cross, mut lost) = ((0.0f32, 0.0f32), (0.0f32, 0.0f32), 0.0f32, 0, 0u32); let mut held: Option<(usize, Vec<u32>, V3, V3)> = None; let mut late = 0.0f32; let mut wrong = None; let mut trace = vec![];
    for f in 0..(seconds * 60.0) as usize {
        let t = f as f32 / 60.0; for &(when, i, to) in turns { if (when * 60.0) as usize == f { s.set[i] = to; } }
        for (k, p) in pulls.iter().enumerate() {
            if (p.from * 60.0) as usize == f {
                let i = (0..was.len() as u32).filter(|i| flat(&s, *i).is_some() && !bound.contains(i)).min_by(|a, b| (v(was[*a as usize]) - p.near).len2().total_cmp(&(v(was[*b as usize]) - p.near).len2())).unwrap(); let at = v(was[i as usize]);
                let holds: Vec<u32> = (0..was.len() as u32).filter(|i| flat(&s, *i).is_some() && !bound.contains(i) && (v(was[*i as usize]) - at).len() < 0.011).collect(); for h in &holds { g.card.pinch(*h, Some(u(v(was[*h as usize]) - at)), grip); } held = Some((k, holds, at, at));
            }
            if (p.to * 60.0) as usize == f { if let Some((_, holds, ..)) = held.take() { for h in holds { g.card.pinch(h, None, 0.0); } } }
        }
        let (w, mut pose) = s.ahead(); g.card.set = Settings { loss: given.loss, passes: given.passes, ..w };
        let h = 1.0 / live::RATE; for (k, p) in pose.iter_mut().enumerate() { p.truncate(hand as usize); let mut at = V3::ZERO; if let Some((n, _, now, start)) = &mut held { if k > 0 { let to = *start + (pulls[*n].way)(t - pulls[*n].from); let way = to - *now; let l = way.len(); if l > 1e-9 { *now += way * ((1.0 - (-30.0 * h).exp()).min(HAND * h / l)); } } at = *now; } p.push(([0.0, 0.0, 0.0, 1.0], u(at))); }
        g.run(live::STEPS, |k, p| pose[k as usize][p]); let (x, c) = g.read(); lost += c[2];
        let mut far: Vec<f32> = edges.iter().map(|(a, b, long)| (v(x[*a as usize]) - v(x[*b as usize])).len() / long - 1.0).collect(); far.sort_by(f32::total_cmp); let (a, b) = (far[far.len() * 99 / 100], far[far.len() - 1]);
        let quick = x.iter().zip(&was).map(|(a, b)| (v(*a) - v(*b)).len() * 60.0).fold(0.0, f32::max); let edge = x.iter().map(|p| v(*p).len()).fold(0.0, f32::max);
        if x.iter().flatten().any(|v| !v.is_finite()) { wrong.get_or_insert(t); break; }
        if b > stretch.1 { stretch.1 = b; } if a > stretch.0 { stretch.0 = a; } if quick > fast.0 { fast = (quick, t); } out = out.max(edge); if t > seconds - 0.5 { late = late.max(quick); }
        was = x.clone(); if f % 6 == 0 { trace.push(format!("{:.1}/{:.0}", quick, b * 100.0)); } s.took_from(x); if f % 10 == 0 { cross = cross.max({ let (mut x, mut t) = (vec![], vec![]); for c in &s.world.cloths { let n = x.len() as u32; x.extend(&c.x[..c.fabric_points]); t.extend(c.tris.iter().map(|t| t.map(|i| i + n))); } cloth::crossed(&x, &t).len() }); }
    }
    println!("{name:34} stretch 99 % {:5.1} % worst {:6.1} %  fastest {:6.1} m/s at {:4.1} s  at the end {:5.2}  out to {:5.2} m  crossed {cross:4} stopped {} lost {}{}", stretch.0 * 100.0, stretch.1 * 100.0, fast.0, fast.1, late, out, lost & 65535, lost >> 16, wrong.map_or(String::new(), |t| format!("  BROKE at {t:.2} s")));
    if std::env::var("TRACE").is_ok() { println!("   speed/stretch each 0.1 s: {}", trace.join(" ")); }
}

fn main() {
    let which = std::env::args().nth(1).unwrap_or_default(); let (d, q) = open();
    let names = ["silk", "cotton", "wool", "canvas"]; let corner = v3(-0.2, -0.2, 0.05);
    let shake: fn(f32) -> V3 = |t| v3(0.35 * (t * 14.0).sin(), 0.25 * (t * 11.0).sin(), 0.15 + 0.15 * (t * 17.0).sin());
    for (i, f) in names.iter().enumerate() {
        let fabric = i as f32;
        let cases: Vec<(String, u32, [f32; 4], f32, Vec<Pull>, Vec<Turn>)> = vec![
            (format!("{f}, ball, left alone"), 5, [fabric, 0.0, 0.0, 0.0], 4.0, vec![], vec![]),
            (format!("{f}, ball, gale 8 m/s"), 5, [fabric, 0.0, 8.0, 0.0], 5.0, vec![], vec![]),
            (format!("{f}, table, shaken by a corner"), 5, [fabric, 1.0, 0.0, 0.0], 5.0, vec![Pull { from: 1.0, to: 3.0, near: corner, way: shake }], vec![]),
            (format!("{f}, table, corner through floor"), 5, [fabric, 1.0, 0.0, 0.0], 4.0, vec![Pull { from: 1.0, to: 2.0, near: corner, way: |t| v3(0.0, 0.0, -0.5 * t.min(0.6)) }], vec![]),
            (format!("{f}, ball, pushed through it"), 5, [fabric, 0.0, 0.0, 0.0], 4.0, vec![Pull { from: 1.0, to: 2.0, near: v3(0.0, 0.0, 0.21), way: |t| v3(0.0, 0.0, -0.3 * t.min(0.3)) }], vec![]),
            (format!("{f}, block, dragged across"), 5, [fabric, 2.0, 0.0, 0.0], 4.0, vec![Pull { from: 1.0, to: 2.2, near: corner, way: |t| v3(1.0, 0.6, 0.0) * t.min(0.7) }], vec![]),
            (format!("{f}, hung, gale 8 m/s"), 5, [fabric, 3.0, 8.0, 0.0], 5.0, vec![], vec![]),
            (format!("{f}, hung, yanked and let go"), 5, [fabric, 3.0, 0.0, 0.0], 5.0, vec![Pull { from: 1.0, to: 1.6, near: v3(0.0, 0.0, 0.0), way: |_| v3(-0.8, 0.5, 0.6) }, Pull { from: 2.5, to: 3.0, near: v3(0.0, 0.0, 0.0), way: |_| v3(0.9, -0.5, -0.2) }], vec![]),
            (format!("{f}, wings, everything at most"), 2, [3.0, 10.0, 60.0, fabric], 5.0, vec![], vec![]),
            (format!("{f}, wings, tip yanked"), 2, [1.2, 3.0, 32.0, fabric], 5.0, vec![Pull { from: 1.0, to: 2.0, near: v3(0.0, 0.55, 0.4), way: |_| v3(-0.6, 0.6, 0.5) }, Pull { from: 3.0, to: 3.6, near: v3(0.0, 0.55, 0.4), way: |_| v3(0.5, -0.9, 0.0) }], vec![]),
            (format!("{f}, wings, stroke slider jumps"), 2, [1.2, 3.0, 32.0, fabric], 5.0, vec![], vec![(1.7, 2, 60.0), (2.6, 2, 5.0), (3.4, 2, 60.0)]),
        ];
        for (name, kind, set, seconds, pulls, turns) in cases { if name.contains(&which) { run(&name, kind, set, seconds, &pulls, &turns, &d, &q); } }
    }
}
