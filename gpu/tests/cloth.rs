//! Cloth against the answers on paper and the tests a fabric laboratory runs. Needs a graphics card.
use softcore::{cloth::*, v3, Mesh, Rigid, V3};
use softcore_gpu::*;
use std::f32::consts::PI;
/// As the page runs it.
const RATE: f32 = 720.0;
const STEPS: u32 = 12;
fn at(p: P) -> V3 { let p = down(p); v3(p[0], p[1], p[2]) }

/// One cloth and the parts round it; `calm` is how fast it loses its speed, 1/s.
struct Try { cloth: Cloth, laid: Laid, scene: Scene, solver: Solver, poses: Vec<([f32; 4], P)>, speed: f32 }
impl Try {
    fn new(flat: &Mesh, size: f32, f: Fabric, battens: &[Batten], parts: &[(Rigid, Mesh)], calm: f32, air: f32, held: impl Fn(V3) -> bool) -> Try {
        let set = Settings { rate: RATE, most: STEPS, near: 0.0015, reach: 0.45 * size, keep: (-calm).exp(), loss: 0.01, air, ..Settings::default() };
        let rigids: Vec<Rigid> = parts.iter().map(|p| p.0.clone()).collect(); let mut scene = Scene::default(); for (r, m) in parts { scene.part(r, m); }
        let cloth = Cloth::new(flat, V3::X, size, f, battens); let by: Vec<Option<usize>> = cloth.x[..cloth.fabric_points].iter().map(|p| held(*p).then_some(0)).collect(); let laid = scene.cloth(&cloth, &by, &rigids, &set);
        let (d, q) = open(); let solver = Solver::new(&d, &q, &scene, NET, set); Try { cloth, laid, scene, solver, poses: rigids.iter().map(pose).collect(), speed: 0.0 }
    }
    fn frame(&mut self) {
        let poses = &self.poses; self.solver.run(STEPS, |_, p| poses[p]); let (x, counts) = self.solver.read(); assert_eq!(counts[2] >> 16, 0, "some points were not searched for contact"); let c = &mut self.cloth; self.speed = 0.0;
        for (i, k) in self.laid.cloth.clone().enumerate() { let now = at(x[k as usize]); self.speed = self.speed.max((now - c.x[i]).len() * 60.0); c.x[i] = now; } self.scene.x = x;
    }
    fn run(&mut self, seconds: f32) { for _ in 0..(seconds * 60.0) as usize { self.frame(); } }
    fn points(&self) -> &[V3] { &self.cloth.x[..self.cloth.fabric_points] }
    /// How far the longest threads are stretched: 99 of 100 less than this.
    fn stretched(&self) -> f32 {
        let c = &self.cloth; let far = |t: &[u32; 3], a: usize, b: usize| { let (a, b) = (t[a] as usize, t[b] as usize); let (p, q) = (c.flat[a], c.flat[b]); let along = (p[0] - q[0]).abs().min((p[1] - q[1]).abs()) < 1e-5; along.then(|| (c.x[a] - c.x[b]).len() / (p[0] - q[0]).hypot(p[1] - q[1]) - 1.0) };
        let mut s: Vec<f32> = c.tris.iter().flat_map(|t| [far(t, 0, 1), far(t, 1, 2), far(t, 2, 0)]).flatten().collect(); s.sort_by(f32::total_cmp); s[s.len() * 99 / 100]
    }
}
/// A part that only holds.
fn wall() -> (Rigid, Mesh) { (Rigid::driven(V3::ZERO, V3::ZERO, 0.0).ghost(), Mesh::default()) }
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
    let mut worst = 0.0f32;
    for (name, f, long) in [("silk", Fabric::SILK, 0.031), ("cotton", Fabric::COTTON, 0.037), ("canvas", Fabric::CANVAS, 0.063)] {
        for size in [long / 4.0, long / 6.0] { let mut t = Try::new(&sheet(v3(-2.0 * size, 0.0, 0.0), long + 2.0 * size, 0.03), size, f, &[], &[wall()], 6.0, 0.0, |p| p.x < 1e-4); t.run(3.0);
        let tip = t.points().iter().fold(V3::ZERO, |a, p| if p.x + p.z.abs() > a.x + a.z.abs() { *p } else { a }); let angle = (-tip.z / tip.x).atan(); let got = long.powi(3) * (angle / 2.0).cos() / (8.0 * angle.tan()) * f.weight * 9.81;
        println!("{name}, grid {:.1} mm: droops {:.0} degrees, bending stiffness {got:.2e} N m, asked for {:.2e}; moving {:.1} mm/s", size * 1e3, angle * 180.0 / PI, f.bend[0], t.speed * 1e3); worst = worst.max((got / f.bend[0] - 1.0).abs()); }
    }
    assert!(worst < 0.2);
}

/// A curtain hung by its top edge hardly stretches, as it falls or at rest.
#[test]
fn a_hung_curtain_does_not_stretch() {
    let mut t = Try::new(&sheet(V3::ZERO, 0.6, 0.12), 0.0085, Fabric::COTTON, &[], &[wall()], 1.0, 0.75, |p| p.x < 1e-4); let mut most = 0.0f32;
    for _ in 0..60 * 5 { t.frame(); most = most.max(t.stretched()); }
    let low = t.points().iter().map(|p| p.z).fold(0.0, f32::min); println!("hangs {:.1} mm of 600; stretched {:.2} % at most as it fell, {:.2} % at rest; moving {:.1} mm/s", -low * 1e3, most * 100.0, t.stretched() * 100.0, t.speed * 1e3);
    assert!((-low - 0.6).abs() < 0.006 && most < 0.06);
}

/// An ash batten under a strip of light silk, clamped at one end, sags as a beam does.
#[test]
fn a_wooden_batten_sags_as_a_beam_does() {
    let (long, wide, thick, clamp) = (0.62, 0.006, 0.0024, 0.02); let light = Fabric { weight: 0.02, ..Fabric::SILK };
    let b = Batten { from: v3(0.0, 0.01, 0.0), to: v3(long, 0.01, 0.0), wide, thick, young: ASH.0, density: ASH.1, clamp: [Some((0, clamp)), None] };
    let mut t = Try::new(&sheet(V3::ZERO, long, 0.02), 0.01, light, &[b], &[wall()], 6.0, 0.0, |_| false); t.run(4.0);
    let tip = at(t.scene.x[t.laid.battens[0].end as usize - 1]); let (ei, q, l) = (ASH.0 * wide * thick.powi(3) / 12.0, (ASH.1 * wide * thick + light.weight * 0.02) * 9.81, long - clamp); let want = q * l.powi(4) / (8.0 * ei);
    println!("batten tip sags {:.2} mm, beam theory {:.2} mm; moving {:.2} mm/s", -tip.z * 1e3, want * 1e3, t.speed * 1e3); assert!((-tip.z / want - 1.0).abs() < 0.03);
}

/// The drape test (Cusick): a round piece 30 cm across on a disc of 18 cm. How much of the ring round the disc its shadow still
/// covers: about 30 % for a limp rayon, 90 % for a starched cotton. The fabrics here are no particular cloth, so there is no
/// exact answer to hold them to. What is held to is that a stiffer fabric covers more.
#[test]
fn drapes_as_fabrics_do_on_the_drape_tester() {
    let all = [("silk", Fabric::SILK), ("cotton", Fabric::COTTON), ("canvas", Fabric::CANVAS)].map(|(name, f)| {
        let table = Mesh::lathe(&[[0.0, -0.02], [0.09, -0.02], [0.09, 0.0], [0.0, 0.0]], 96); let mut t = Try::new(&disc(0.15, 0.003), 0.0075, f, &[], &[(Rigid::driven(V3::ZERO, V3::ZERO, 0.0), table)], 0.5, 0.75, |_| false); t.run(4.0); let c = &t.cloth;
        // its shadow, by small squares
        let mut seen = std::collections::HashSet::new();
        for t in &c.tris { let p = t.map(|i| c.x[i as usize]); for a in 0..=8 { for b in 0..=8 - a { let q = p[0] + (p[1] - p[0]) * (a as f32 / 8.0) + (p[2] - p[0]) * (b as f32 / 8.0); seen.insert([(q.x * 500.0).floor() as i32, (q.y * 500.0).floor() as i32]); } } }
        let share = (seen.len() as f32 / 250000.0 - PI * 0.0081) / (PI * (0.0225 - 0.0081)); println!("{name}: drape {:.0} %, {} points, {} crossings, moving {:.1} mm/s", share * 100.0, c.fabric_points, c.crossings(), t.speed * 1e3); assert_eq!(c.crossings(), 0, "{name}"); share
    });
    assert!(all[0] < all[1] && all[1] < all[2]);
}

/// Nothing passes through itself or the ball in any frame: a sheet of silk let fall on a ball, and one whipped about by the wind.
#[test]
fn silk_never_passes_through_itself() {
    let floor = Mesh { verts: vec![v3(-2.0, -2.0, 0.0), v3(2.0, -2.0, 0.0), v3(2.0, 2.0, 0.0), v3(-2.0, 2.0, 0.0)], tris: vec![[0, 1, 2], [0, 2, 3]] }; let still = |p: V3| Rigid::driven(p, V3::ZERO, 0.0); let ball = v3(0.0, 0.0, 0.15);
    let mut fall = Try::new(&sheet(v3(-0.14, -0.16, 0.24), 0.3, 0.3), 0.0075, Fabric::SILK, &[], &[(still(V3::ZERO), floor), (still(ball), Mesh::rounded(V3::ZERO, 0.05, 24))], 0.2, 0.75, |_| false);
    let mut hung = Try::new(&sheet(V3::ZERO, 0.3, 0.3), 0.0075, Fabric::SILK, &[], &[wall()], 0.2, 0.75, |p| p.x < 1e-4 && (p.y - 0.15).abs() > 0.138);
    for f in 0..150 {
        hung.solver.card.set.wind = up([-4.0 * (1.0 + 0.4 * (f as f32 * 0.05).sin()), 1.0, 0.0]);
        for (name, t) in [("on a ball", &mut fall), ("in the wind", &mut hung)] { t.frame(); assert_eq!(t.cloth.crossings(), 0, "{name}, frame {f}"); }
        let deep = fall.points().iter().map(|p| (0.05 - (*p - ball).len()).max(-p.z)).fold(f32::MIN, f32::max); assert!(deep < 1e-4, "{:.2} mm inside a part, frame {f}", deep * 1e3);
    }
    println!("150 frames each, nothing crossed");
}
