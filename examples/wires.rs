//! How long a soft wire takes for one step when forces run, and where it goes: `wires [file]` writes its
//! middle every sixtieth of a second to the file, or says how far it is from what the file has.
//! Wires as on a small robot, each with one end on a part that swings for two seconds, then rests. The
//! last is nearly taut and snaps to and fro: where it goes is chance.
use softcore::part::{Place, Soft, Straight, Stuff, STEP};
use softcore::{v3, Quat, V3};
use std::sync::Arc;
use std::time::Instant;

fn main() {
    let copper = Stuff { young: 2e8, poisson: 0.4, density: 3500.0 };
    let (mut all, mut lines) = (vec![], String::new());
    // diameter, length, how far apart the ends are along x (mm), how far the far end turns (rad)
    for (wide, long, apart, turns) in [(1.5f32, 60.0f32, 50.0f32, 0.6f32), (1.5, 140.0, 110.0, 0.9), (3.0, 180.0, 150.0, 0.5), (1.0, 42.0, 34.0, 0.4), (1.0, 40.0, 38.0, 0.3)] {
        let part = Arc::new(Straight::wire(wide * 1e-3, long * 1e-3, copper).expect("a wire"));
        let mut s = Soft::new(part, (Quat::ID, V3::ZERO), 2);
        // the far end goes round a joint 20 mm under the middle, and stands still at the end
        let at = |t: f32| -> [Place; 2] {
            let (a, joint) = (if t < 2.0 { turns * (1.0 - (t * 7.0).cos()) * 0.5 } else { turns * (1.0 - 14f32.cos()) * 0.5 }, v3(0.5 * apart, 0.0, -20.0) * 1e-3);
            let q = Quat::turn(V3::Y, a);
            [(Quat::ID, V3::ZERO), (q, joint + q.rot(v3((apart - long) * 1e-3, 0.0, 0.0) - joint))]
        };
        for _ in 0..240 { s.go(&at(0.0), 1.0 / 60.0); }
        let (mut ask, mut go, mut rest) = (vec![], vec![], vec![]);
        let (mut v, mut norm) = (vec![], vec![]);
        for i in 0..(3.0 / STEP) as usize {
            let t = i as f32 * STEP as f32;
            let to = at(t + STEP as f32);
            // where the joints are thought to go is a little off, as it is in an assembly
            let off = V3::Z * 1e-6;
            let now = Instant::now();
            let lean = s.lean(&[to[0], (to[1].0, to[1].1 + off)], STEP);
            let mid = Instant::now();
            s.follow(&to, STEP);
            let end = Instant::now();
            assert!(lean.force[0][2].is_finite());
            if t < 2.0 { ask.push(mid - now); go.push(end - mid); } else if t > 2.5 { rest.push(end - now); }
            if i % 16 == 15 {
                s.shape(&mut v, &mut norm);
                let m = v[v.len() / 2];
                lines += &format!("{:.4} {:.4} {:.4} {:.3e}\n", m.x * 1e3, m.y * 1e3, m.z * 1e3, lean.force[0][2]);
            }
        }
        // the middle one: what else the computer does is none of the wire's time
        let [ask, go, rest] = [ask, go, rest].map(|mut v| { v.sort(); v[v.len() / 2].as_secs_f64() * 1e6 });
        println!("{wide} mm, {long} mm long: {ask:.1} us to ask, {go:.1} to go, {:.1} in all; at rest {rest:.1}", ask + go);
        all.push(ask + go);
    }
    println!("45 of them: {:.2} ms a step", all.iter().sum::<f64>() / all.len() as f64 * 45e-3);
    let Some(file) = std::env::args().nth(1) else { return };
    let Ok(was) = std::fs::read_to_string(&file) else { std::fs::write(&file, lines).expect("written"); return };
    let read = |s: &str| s.lines().map(|l| l.split(' ').filter_map(|w| w.parse::<f64>().ok()).collect::<Vec<_>>()).collect::<Vec<_>>();
    let far = |a: &[f64], b: &[f64]| (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt();
    let off: Vec<(f64, f64)> = read(&lines).iter().zip(&read(&was)).map(|(a, b)| (far(a, b), (a[3] - b[3]).abs())).collect();
    for (k, o) in off.chunks(180).enumerate() { println!("wire {k}: {:.4} mm off at most, {:.4} in the middle of it all; force {:.1e} N", o.iter().map(|o| o.0).fold(0.0, f64::max), o.iter().map(|o| o.0).sum::<f64>() / o.len() as f64, o.iter().map(|o| o.1).fold(0.0, f64::max)); }
}
