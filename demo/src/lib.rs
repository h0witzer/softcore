//! Six assemblies with soft parts, each part modeled straight or flat, and what the page calls.
pub mod design;
pub mod live;
pub use design::{Copies, Design, Motion};
pub use live::Live;
use softcore::fine::Measured;
use softcore::math::*;
use softcore::*;
use std::cell::RefCell;
use std::f32::consts::{PI, TAU};

const STEEL: V3 = v3(0.62, 0.66, 0.70);
const DARK: V3 = v3(0.23, 0.26, 0.30);
const RUBBER: V3 = v3(0.13, 0.15, 0.17);
const ORANGE: V3 = v3(0.93, 0.45, 0.13);
const WOOD: V3 = v3(0.70, 0.50, 0.30);
/// The fabrics to choose from, and their colours.
const FABRICS: [(Fabric, V3); 4] = [(Fabric::SILK, v3(0.62, 0.13, 0.17)), (Fabric::COTTON, v3(0.90, 0.89, 0.86)), (Fabric::WOOL, v3(0.33, 0.40, 0.47)), (Fabric::CANVAS, v3(0.86, 0.79, 0.64))];
const BLUE: V3 = v3(0.20, 0.48, 0.78);

pub struct Scene {
    pub world: World, kind: u32, pub t: f32, pub steps: usize, pub set: [f32; 6],
    /// The settings on their way to where the sliders are: what drives a part never jumps, and wind and strokes start from none.
    eased: [f32; 6],
    skins: Vec<(Skin, usize)>, rod: Option<Rod>, free: usize,
    /// The hose's vertices and their colours, for turning it red where it is too short.
    hose: std::ops::Range<usize>, black: Vec<V3>,
    pub verts: Vec<V3>, normals: Vec<V3>, colours: Vec<V3>,
    /// Where each vertex lies on its flat piece of fabric, m, and which fabric it is, from 1; 0 for none.
    weave: Vec<V3>, pub tris: Vec<[u32; 3]>, pub stats: [f32; 4],
    /// How many steps of this frame are done, and the pressing summed over them.
    done: usize, sum: f32,
    /// Its cloth, where it runs on the graphics card.
    pub live: Option<Live>,
    /// What is on the board, the hub of each copy of it, how far its beat or turn has come and how fast it goes, turns a second.
    pub design: Design, hubs: Vec<usize>, beat: f32, speed: f32,
    /// What all of it weighs, kg, and how much it resists being turned, kg m².
    pub heavy: f32, lazy: f32,
}
/// The height of the stand the gripper's part waits on.
const STAND: f32 = 0.034;
fn ease(t: f32) -> f32 { let t = t.clamp(0.0, 1.0); t * t * (3.0 - 2.0 * t) }

impl Scene {
    /// Scene `kind` with its sliders at `set`; the canvas scene with the wings it opens with.
    pub fn new(kind: u32, set: [f32; 6]) -> Scene { let mut d = Design::sample(0); (d.rate, d.wind, d.stroke, d.fabric) = (set[0], set[1], set[2] * PI / 180.0, set[3] as usize); Scene::with(kind, set, d, POINTS) }
    /// The canvas scene with what is drawn on the board, its canvas laid out with about so many points.
    pub fn of(d: Design, points: f32) -> Scene { Scene::with(2, [d.rate, d.wind, d.stroke * 180.0 / PI, d.fabric as f32, 0.0, 0.0], d, points) }
    fn with(kind: u32, set: [f32; 6], design: Design, points: f32) -> Scene {
        let mut s = Scene { world: World::new(), kind, t: 0.0, steps: 16, set, eased: set, skins: vec![], rod: None, free: usize::MAX, hose: 0..0, black: vec![], verts: vec![], normals: vec![], colours: vec![], weave: vec![], tris: vec![], stats: [0.0; 4], done: 0, sum: 0.0, live: None, design, hubs: vec![], beat: 0.0, speed: 0.0, heavy: 0.0, lazy: 1.0 };
        match kind { 0 => s.arm(), 1 => s.gripper(), 2 => s.canvas(points), 3 => s.boot(), 4 => s.lamp(), _ => s.drape() }
        if s.live.is_some() { (s.eased[1], s.eased[2]) = (0.0, 0.0); }
        s.show();
        s
    }
    fn skin(&mut self, skin: Skin, mesh: &Mesh, colour: V3) {
        let n = self.colours.len() as u32;
        self.colours.extend(mesh.verts.iter().map(|_| colour));
        self.weave.resize(self.colours.len(), V3::ZERO);
        self.tris.extend(mesh.tris.iter().map(|t| t.map(|i| i + n)));
        self.skins.push((skin, n as usize));
    }
    fn part(&mut self, r: Rigid, mesh: Mesh, colour: V3) -> usize {
        if let Some(l) = &mut self.live { l.part(&r, &mesh); }
        let rigid = self.world.add_part(r);
        self.skin(Skin::Part { rigid, verts: mesh.verts.clone() }, &mesh, colour);
        rigid
    }

    /// A two-link arm and a hose modeled straight, its ends carried to their fittings.
    fn arm(&mut self) {
        let table = Rigid::driven(v3(0.0, 0.0, -0.05), v3(2.0, 2.0, 0.05), 0.0);
        self.world.add_part(table);
        let post = Mesh::lathe(&[[0.0, 0.0], [0.075, 0.0], [0.075, 0.018], [0.042, 0.018], [0.042, 0.25], [0.0, 0.25]], 48);
        self.part(Rigid::driven(V3::ZERO, v3(0.0, 0.0, 0.25), 0.042).shaped(&post), post, DARK);
        for (l, c) in [(0.26, STEEL), (0.24, ORANGE)] {
            let mut m = Mesh::cuboid(v3(0.022, 0.02, l / 2.0)).moved(Quat::ID, V3::Z * (l / 2.0));
            let hub = Mesh::lathe(&[[0.0, -0.028], [0.036, -0.028], [0.036, 0.028], [0.0, 0.028]], 40).moved(Quat::turn(V3::X, PI / 2.0), V3::ZERO);
            m.add(&hub);
            // the contact box sits about its own middle; the drive puts it there
            for v in &mut m.verts { *v -= V3::Z * (l / 2.0); }
            self.part(Rigid::driven(V3::ZERO, v3(0.018, 0.016, l / 2.0 - 0.004), 0.006).shaped(&m), m, c);
        }
        let (len, r) = (self.set[0] * 1e-3, 0.008);
        let place = (Quat::turn(V3::Y, PI / 2.0), v3(-len / 2.0, -0.24, 0.16));
        let nut = |s: f32| { let mut m = Mesh::lathe(&[[0.0, 0.0], [0.013, 0.0], [0.013, 0.016], [0.0105, 0.018], [0.0105, 0.034], [0.0, 0.034]], 6); if s < 0.0 { m = m.moved(Quat::turn(V3::X, PI), V3::ZERO); } m };
        let mut ends = [None; 2];
        for (k, at) in [place.1, place.1 + V3::X * len].into_iter().enumerate() {
            let mut fit = Rigid::driven(at, V3::ZERO, 0.0).ghost();
            fit.q = place.0;
            ends[k] = Some(self.part(fit, nut(if k == 0 { 1.0 } else { -1.0 }), STEEL));
        }
        let rings: Vec<[f32; 2]> = (0..=160).map(|i| [r, len * i as f32 / 160.0]).collect();
        let hose = Mesh::lathe(&rings, 20);
        let (rod, skin) = self.world.add_rod(&hose, len, 64, Hose { bend: self.set[1] * 0.02, twist: self.set[1] * 0.02, mass_per_m: 0.18, radius: r }, place, ends, 1 << ends[0].unwrap_or(0) | 1 << ends[1].unwrap_or(0));
        self.world.damping = 1.2;
        // a painted line down the hose shows its twist
        let n = self.colours.len();
        self.skin(skin, &hose, RUBBER);
        for (c, v) in self.colours[n..].iter_mut().zip(&hose.verts) { if v.y.atan2(v.x).abs() < 0.4 { *c = v3(0.95, 0.85, 0.2); } }
        self.hose = n..self.colours.len();
        self.black = self.colours[n..].to_vec();
        self.rod = Some(rod);
    }

    /// Two ribbed rubber fingers and a part on the table.
    fn gripper(&mut self) {
        self.steps = 60;
        self.world.damping = 2.0;
        self.world.add_part(Rigid::driven(v3(0.0, 0.0, -0.05), v3(2.0, 2.0, 0.05), 0.0));
        let (half, r) = match self.set[1] as u32 { 0 => (V3::ZERO, 0.027), 1 => (v3(0.019, 0.017, 0.022), 0.004), _ => (v3(0.011, 0.011, 0.022), 0.004) };
        // on a stand, so the fingers reach past its middle and can wrap it
        self.part(Rigid::driven(v3(0.0, 0.0, STAND / 2.0), v3(0.007, 0.007, STAND / 2.0), 0.0), Mesh::lathe(&[[0.0, -STAND / 2.0], [0.022, -STAND / 2.0], [0.022, 0.004 - STAND / 2.0], [0.008, 0.008 - STAND / 2.0], [0.008, STAND / 2.0 - 0.003], [0.011, STAND / 2.0], [0.0, STAND / 2.0]], 40), DARK);
        let mut part = Rigid::free(v3(0.0, 0.0, STAND + half.z + r), half, r, 0.08);
        part.friction = self.set[2];
        let mesh = if self.set[1] > 1.5 {
            // a vase: belly, neck and lip, all felt by the fingers
            let at = |a: f32| if a < 0.55 { 0.016 + 0.0105 * (PI * a / 0.55).sin().max(0.0).powf(0.8) } else { 0.0115 + 0.0045 * (0.5 + 0.5 * (TAU * (a - 0.55) / 0.72).cos()) };
            let mut p = vec![[0.0, -0.026]];
            p.extend((0..=28).map(|i| { let a = i as f32 / 28.0; [at(a), -0.026 + 0.052 * a] }));
            p.push([0.0, 0.026]);
            Mesh::lathe(&p, 48)
        } else { Mesh::rounded(half, r, 24) };
        part = part.shaped(&mesh);
        self.free = self.part(part, mesh, BLUE);
        let palm = Mesh::cuboid(v3(0.085, 0.02, 0.012));
        self.part(Rigid::driven(v3(0.0, 0.0, 0.128), V3::ZERO, 0.0).ghost(), palm, DARK);
        for s in [1.0f32, -1.0] {
            // the finger: a contact wall, a sloping back, ribs between them and a root
            let slab = |p: [[f32; 2]; 4]| { let p = if s > 0.0 { p } else { [p[1], p[0], p[3], p[2]].map(|q| [-q[0], q[1]]) }; Mesh::prism(p, -0.009, 0.009) };
            let mut m = slab([[0.0, 0.0], [0.006, 0.0], [0.006, 0.09], [0.0, 0.09]]);
            m.add(&slab([[0.0055, 0.0], [0.0115, 0.0], [0.036, 0.09], [0.029, 0.09]]));
            for z in [0.022, 0.042, 0.062] { let x = 0.008 + 0.0245 * z / 0.09; m.add(&slab([[0.0055, z], [x, z - 0.003], [x + 0.001, z + 0.001], [0.0055, z + 0.0045]])); }
            m.add(&slab([[0.0, 0.081], [0.036, 0.081], [0.036, 0.09], [0.0, 0.09]]));
            let at = v3(s * 0.045, 0.0, 0.012);
            let m = m.moved(Quat::ID, at);
            let jaw = self.part(Rigid::driven(at + v3(s * 0.018, 0.0, 0.096), V3::ZERO, 0.0).ghost(), Mesh::cuboid(v3(0.02, 0.014, 0.007)), STEEL);
            let shown = m.clone().refined(0.006);
            let skin = self.world.add_rubber(&m, 0.006, Rubber { young: self.set[3] * 1e6, poisson: 0.42, density: 1100.0 }, move |p| (p.z > at.z + 0.083).then_some(jaw), 0);
            self.skin(skin, &shown, ORANGE);
        }
    }

    /// A rubber boot modeled straight over a ball joint, a lever swinging in the joint.
    fn boot(&mut self) {
        self.steps = 16;
        self.world.damping = 1.0;
        let post = Mesh::lathe(&[[0.0, 0.0], [0.032, 0.0], [0.032, 0.003], [0.0165, 0.005], [0.0165, BOOT_AT - 0.001], [0.0133, BOOT_AT - 0.001], [0.0133, BOOT_AT + 0.005], [0.004, BOOT_AT + 0.008], [0.004, BALL - 0.003], [0.0, BALL - 0.003]], 56);
        let post = self.part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).shaped(&post), post, DARK);
        let ball = Mesh::rounded(V3::ZERO, 0.0055, 20);
        self.part(Rigid::driven(v3(0.0, 0.0, BALL), V3::ZERO, 0.0).shaped(&ball), ball, STEEL);
        // the lever, about the ball: a stem in the boot, a shoulder its collar sits on, a link
        let top = BOOT_LONG / 2.0;
        let mut lever = Mesh::lathe(&[[0.0, 0.003], [0.004, 0.003], [0.004, top - 0.008], [0.0133, top - 0.005], [0.0133, top + 0.001], [0.0165, top + 0.001], [0.0165, top + 0.005], [0.0055, top + 0.012], [0.0045, top + 0.066], [0.0, top + 0.066]], 56);
        lever.add(&Mesh::rounded(V3::ZERO, 0.0095, 24).moved(Quat::ID, V3::Z * (top + 0.072)));
        let lever = self.part(Rigid::driven(v3(0.0, 0.0, BALL), V3::ZERO, 0.0).shaped(&lever), lever, ORANGE);
        let Some(mut made) = Measured::read(include_bytes!("../boot.bin")) else { return };
        let mut mesh = boot_mesh();
        if self.set[3] > 0.5 {
            // half of it, its cut faces closed: across the wall from the outside to the inside
            mesh.tris.retain(|t| t.iter().all(|i| mesh.verts[*i as usize].y > -1e-6));
            let ring = mesh.verts.len() / BOOT_SIDES;
            let line = (ring - 4) / 2;
            for (side, turned) in [(0, false), (BOOT_SIDES / 2, true)] {
                let n = mesh.verts.len() as u32;
                for i in 0..line { for k in [i, 2 * line + 1 - i] { let v = side * ring + k; mesh.verts.push(mesh.verts[v]); made.verts.push(made.verts[v]); } }
                for i in 0..line as u32 - 1 { let a = n + 2 * i; for t in [[a, a + 1, a + 3], [a, a + 3, a + 2]] { mesh.tris.push(if turned { [t[0], t[2], t[1]] } else { t }); } }
            }
        }
        let skin = self.world.add_chain(made, (Quat::ID, V3::Z * BOOT_AT), [Some(post), Some(lever)]);
        self.skin(skin, &mesh, RUBBER * 1.3);
        let cut = self.colours.len() - (mesh.verts.len() - boot_mesh().verts.len());
        for c in &mut self.colours[cut..] { *c = v3(0.62, 0.66, 0.70); }
    }

    /// A lamp arm held up by two steel springs, modeled relaxed and hooked over their pins.
    fn lamp(&mut self) {
        self.steps = 16;
        self.world.damping = 0.8;
        let along_y = |r: f32, half: f32, at: V3| Mesh::lathe(&[[0.0, -half], [r, -half], [r, half], [0.0, half]], 32).moved(Quat::turn(V3::X, PI / 2.0), at);
        let mut base = Mesh::lathe(&[[0.0, 0.0], [0.052, 0.0], [0.052, 0.003], [0.007, 0.007], [0.0055, HINGE.z - 0.012], [0.0, HINGE.z - 0.012]], 56);
        // a fork at the hinge, and the horn that carries the springs' lower pin
        base.add(&along_y(0.0035, 0.0125, HINGE));
        for s in [1.0f32, -1.0] { base.add(&Mesh::prism([[-0.0055, -0.016], [0.0055, -0.016], [0.0055, 0.006], [-0.0055, 0.006]], s * 0.0105 - 0.0015, s * 0.0105 + 0.0015).moved(Quat::ID, HINGE)); }
        base.add(&along_y(0.0045, 0.012, HINGE - V3::Z * 0.0135));
        let (a, b) = (v3(0.0, 0.0, -0.0135), HORN);
        let side = v3(-(b - a).z, 0.0, (b - a).x).unit() * 0.003;
        base.add(&Mesh::prism([a - side, b - side, b + side, a + side].map(|p| [p.x, p.z]), -0.0025, 0.0025).moved(Quat::ID, HINGE));
        base.add(&along_y(PIN, 0.0225, HINGE + HORN));
        self.part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).shaped(&base), base, DARK);
        // the arm lies along X from the hinge
        let mut arm = Mesh::lathe(&[[0.0, 0.0], [0.0045, 0.0], [0.0045, 0.27], [0.0, 0.27]], 32).moved(Quat::turn(V3::Y, PI / 2.0), V3::ZERO);
        arm.add(&along_y(0.0085, 0.0085, V3::ZERO));
        arm.add(&along_y(PIN, 0.0225, V3::X * ARM_PIN));
        arm.add(&Mesh::rounded(V3::ZERO, 0.0075, 20).moved(Quat::ID, V3::X * ARM_PIN));
        arm.add(&Mesh::lathe(&[[0.0, 0.008], [0.010, 0.006], [0.013, -0.004], [0.034, -0.046], [0.0325, -0.046], [0.0115, -0.005], [0.0, -0.002]], 48).moved(Quat::turn(V3::Y, 0.5), V3::X * 0.272));
        let arm = self.part(Rigid::driven(HINGE, V3::ZERO, 0.0).shaped(&arm), arm, ORANGE);
        self.world.rigids[arm].q = Quat::turn(V3::Y, -lamp_angle(0.0, &self.set));
        debug_assert_eq!(arm, 1);
        let Some(made) = Measured::read(include_bytes!("../spring.bin")) else { return };
        let (mesh, _) = spring_mesh();
        for s in [1.0f32, -1.0] {
            let ends = spring_ends(lamp_angle(0.0, &self.set), 0.0).map(|(p, q)| { let mut r = Rigid::driven(p + V3::Y * (s * SIDE), V3::ZERO, 0.0).ghost(); r.q = q; self.world.add_part(r) });
            let (q, at) = { let r = &self.world.rigids[ends[0]]; (r.q, r.pos + r.q.rot(V3::Z * SPRING.1)) };
            let skin = self.world.add_chain(made.clone(), (q, at), ends.map(Some));
            // the swivels stand in for the hooks; the parts they hang on are the base and the arm
            if let Some(c) = self.world.chains.last_mut() { c.loss = 1e-5; c.joined = [Some(0), Some(1)]; }
            self.skin(skin, &mesh, STEEL);
        }
    }

    /// A flat piece of fabric and the battens sewn to it: which part holds a place of the flat piece, how much fuller it is cut there,
    /// and where that place starts; the last is asked of the battens too.
    fn cloth(&mut self, flat: &Mesh, grain: V3, size: f32, fabric: usize, battens: &[Batten], held: impl Fn(V3) -> Option<usize>, fuller: impl Fn(V3) -> [f32; 3], start: impl Fn(V3, bool) -> V3) {
        let (f, colour) = FABRICS[fabric.min(3)];
        let (skin, mesh) = self.world.add_cloth(flat, grain, size, f, battens);
        let k = self.world.cloths.len() - 1;
        let c = &mut self.world.cloths[k];
        let n = c.fabric_points;
        let by: Vec<Option<usize>> = c.x[..n].iter().map(|p| held(*p)).collect();
        for (t, s) in c.tris.iter().zip(&mut c.fuller) { *s = fuller(t.iter().fold(V3::ZERO, |s, i| s + c.x[*i as usize]) * (1.0 / 3.0)); }
        for (i, p) in c.x.iter_mut().enumerate() { *p = start(*p, i < n); }
        if let Some(l) = &mut self.live { let set = l.set; let laid = l.lay.cloth(&self.world.cloths[k], &by, &self.world.rigids, &set); l.laid.push(laid); for i in 0..battens.len() { l.stick(k, i); } }
        let n = self.colours.len();
        self.skin(skin, &mesh, colour);
        for (w, p) in self.weave[n..].iter_mut().zip(&self.world.cloths[k].flat) { *w = v3(p[0], p[1], fabric as f32 + 1.0); }
        for (i, b) in battens.iter().enumerate() {
            let long = (b.to - b.from).len();
            let mesh = Mesh::cuboid(v3(b.wide / 2.0, b.thick / 2.0, long / 2.0)).moved(Quat::ID, V3::Z * (long / 2.0)).refined(0.012);
            let skin = self.world.batten(k, i, &mesh);
            self.skin(skin, &mesh, WOOD);
        }
    }

    /// What is drawn on the board, as often as it is there, each with a hub that holds it and is driven.
    fn canvas(&mut self, points: f32) {
        let d = self.design.clone();
        let count = d.count();
        // a ribbon needs a few cells across it, however few that makes along the whole
        let size = (d.area() * count as f32 / points).sqrt().clamp(0.005, 0.05).min((d.area() / d.edge()).max(0.002));
        self.live = Some(Live::new(size, 0.8, 0.15 * size));
        let middle = V3::Z * d.high();
        let mut floor = Rigid::driven(v3(0.0, 0.0, -0.05), v3(4.0, 4.0, 0.05), 0.0);
        floor.friction = 0.4;
        if let Some(l) = &mut self.live { l.part(&floor, &Mesh::cuboid(floor.half)); l.lay.parts[0].wide = true; }
        self.world.add_part(floor);
        // what turns, turns on a post; what flaps in a pair has a body
        match (d.motion, d.copies) {
            (Motion::Turn | Motion::Blown, _) => {
                let (r, back) = (0.006, 0.05 * d.tilt.sin());
                let mut post = Mesh::lathe(&[[0.0, 0.0], [0.07, 0.0], [0.07, 0.004], [r, 0.010], [r, middle.z - 0.03 * d.tilt.cos() - 0.5 * d.rise.abs()], [0.0, middle.z - 0.03 * d.tilt.cos() - 0.5 * d.rise.abs()]], 40).moved(Quat::ID, d.axis() * -back);
                if back > 0.01 { post.add(&Mesh::lathe(&[[0.0, -back - r], [r, -back - r], [r, 0.0], [0.0, 0.0]], 24).moved(d.stands(), middle)); }
                self.part(Rigid::driven(V3::ZERO, V3::ZERO, 0.0).shaped(&post), post, DARK);
            }
            (Motion::Flap, Copies::Pair) => { self.part(Rigid::driven(middle + d.stands().rot(V3::X * -0.05), V3::ZERO, 0.0).ghost(), Mesh::rounded(v3(0.17, 0.0, 0.0), 0.007, 20).moved(d.stands(), V3::ZERO), WOOD * 0.55); }
            _ => {}
        }
        let mut ring = d.ring();
        if (0..ring.len()).map(|i| { let (a, b) = (ring[i], ring[(i + 1) % ring.len()]); a[0] * b[1] - a[1] * b[0] }).sum::<f32>() < 0.0 { ring.reverse(); }
        let flat = |p: V3| [p.x, p.y];
        for k in 0..count {
            let hub = self.world.rigids.len();
            let (battens, stiff) = d.battens(k, hub);
            let shape = d.hub(k, &stiff, middle);
            let mut r = Rigid::driven(middle, V3::ZERO, 0.0);
            // a mast is in the canvas's way; a clamp is not, for the canvas is in it
            if d.rise == 0.0 { r = r.ghost(); }
            self.part(r, shape, WOOD * 0.55);
            self.hubs.push(hub);
            let mut outline: Vec<V3> = ring.iter().map(|p| { let p = d.copy(k, *p); v3(p[0], p[1], 0.0) }).collect();
            let mirrored = d.copies == Copies::Pair && k == 1;
            if mirrored { outline.reverse(); }
            let grain = d.copy(k, [1.0, 0.0]);
            let (place, fuller) = (d.place(), d.fuller());
            self.cloth(&Mesh::sheet(&outline), v3(grain[0], grain[1], 0.0), size, d.fabric, &battens, |p| d.holds_at(d.uncopy(k, flat(p))).then_some(hub),
                |p| { let s = fuller(d.uncopy(k, flat(p))); [s[0], if mirrored { -s[1] } else { s[1] }, s[2]] }, |p, canvas| place(k, d.uncopy(k, flat(p)), canvas));
        }
        if let Some(l) = &mut self.live { l.about = (middle, d.axis()); let m = &l.lay.mass; self.heavy = m.iter().sum(); self.lazy = 1e-5 + l.lay.x.iter().zip(m).map(|(x, m)| { let p = softcore_gpu::down(*x); m * (v3(p[0], p[1], p[2]) - middle).cross(d.axis()).len2() }).sum::<f32>() * 1.2; }
    }

    /// A square of fabric let fall over a part, or hung by two corners.
    fn drape(&mut self) {
        const SIZE: f32 = 0.0085;
        let mut l = Live::new(SIZE, 0.7, 0.001);
        let mut floor = Rigid::driven(v3(0.0, 0.0, -0.05), v3(2.0, 2.0, 0.05), 0.0);
        floor.friction = 0.4;
        l.part(&floor, &Mesh::cuboid(floor.half));
        l.lay.parts[0].wide = true;
        self.live = Some(l);
        self.world.add_part(floor);
        let hung = self.set[1] > 2.5;
        let (solid, colour) = match self.set[1] as u32 {
            0 => { let mut m = Mesh::lathe(&[[0.0, 0.0], [0.055, 0.0], [0.055, 0.004], [0.009, 0.010], [0.009, 0.09], [0.0, 0.09]], 48); m.add(&Mesh::rounded(V3::ZERO, 0.062, 40).moved(Quat::ID, V3::Z * 0.145)); (m, BLUE) }
            1 => (Mesh::lathe(&[[0.0, 0.0], [0.07, 0.0], [0.07, 0.004], [0.011, 0.012], [0.011, 0.17], [0.10, 0.18], [0.10, 0.19], [0.0, 0.19]], 72), DARK),
            2 => (Mesh::rounded(v3(0.075, 0.055, 0.07), 0.004, 24).moved(Quat::turn(V3::Z, 0.5), V3::Z * 0.074), ORANGE),
            _ => (Mesh::lathe(&[[0.0, -0.21], [0.0035, -0.21], [0.0035, 0.21], [0.0, 0.21]], 24).moved(Quat::turn(V3::X, PI / 2.0), V3::Z * 0.42), STEEL),
        };
        let mut r = Rigid::driven(V3::ZERO, V3::ZERO, 0.0);
        r.collides = !hung;
        let part = self.part(r, solid, colour);
        let (half, z) = (0.21, if hung { 0.42 } else { 0.225 });
        let at = if hung { v3(0.0, -half, z) } else { v3(-half + 0.012, -half - 0.008, z) };
        let long = 2.0 * half;
        let flat = Mesh { verts: vec![at, at + V3::X * long, at + V3::X * long + V3::Y * long, at + V3::Y * long], tris: vec![[0, 1, 2], [0, 2, 3]] };
        // no fabric falls perfectly level: a square let go flat would drape in perfect mirror images
        self.cloth(&flat, V3::X, SIZE, self.set[0] as usize, &[], |p| (hung && p.x < 1e-3 && (p.y.abs() > half - 0.012)).then_some(part), |_| [1.0, 0.0, 1.0], |p, _| p + V3::Z * (0.004 * (p.x * 9.0 + 1.0).sin() * (p.y * 7.0).cos()));
    }

    /// The vertices of the soft parts, each part's first and last.
    pub fn soft(&self) -> Vec<std::ops::Range<usize>> {
        let ends = self.skins.iter().skip(1).map(|s| s.1).chain([self.verts.len()]);
        self.skins.iter().zip(ends).filter(|((s, _), _)| !matches!(s, Skin::Part { .. })).map(|((_, from), to)| *from..to).collect()
    }
    pub fn frame(&mut self) { while !self.one_step() {} }
    /// One step of a frame, so that a slow one can be drawn on its way. Gives whether that ends it.
    pub fn one_step(&mut self) -> bool {
        let h = 1.0 / 60.0 / self.steps as f32;
        self.t += h;
        let (t, set, kind) = (self.t, self.set, self.kind);
        self.world.step(h, |r| drive(kind, r, t, &set));
        if self.free != usize::MAX { self.sum += self.world.pressed[self.free]; }
        self.done += 1;
        if self.done < self.steps { return false; }
        self.done = 0;
        let pressed = std::mem::take(&mut self.sum);
        let share = 1.0 / self.steps as f32;
        let kind_is_boot = self.kind == 3;
        self.stats = match self.rod {
            Some(rod) => [self.world.tightest_bend(rod) * 1e3, (self.world.rod_length(rod) / rod.len - 1.0) * 100.0, 0.0, 0.0],
            None if self.free != usize::MAX => { let p = &self.world.rigids[self.free]; let low = STAND + if self.set[1] > 0.5 { 0.026 } else { 0.027 }; [pressed * share * 0.5, (p.pos.z - low) * 1e3, 0.0, 0.0] }
            None if self.kind == 4 => { let r = &self.world.rigids; let long = (r[3].pos - r[2].pos).len(); [(long - 2.0 * SPRING.1) * 1e3, self.world.chains.first().map_or(0, |c| c.frames()) as f32, 0.0, 0.0] }
            None if kind_is_boot => { let up = self.world.rigids[2].q.rot(V3::Z).z; [up.clamp(-1.0, 1.0).acos() * 180.0 / PI, self.world.chains.first().map_or(0, |c| c.frames()) as f32, 0.0, 0.0] }
            None => [0.0; 4],
        };
        if self.rod.is_some() {
            let red = ((self.stats[1] - 0.6) / 0.6).clamp(0.0, 1.0);
            for (c, was) in self.colours[self.hose.clone()].iter_mut().zip(&self.black) { *c = was.lerp(v3(0.85, 0.10, 0.08), red); }
        }
        self.show();
        true
    }
    /// Where the parts are in the next frame of a scene on the card, step by step, and what blows and pulls.
    pub fn ahead(&mut self) -> (softcore_gpu::Settings, Vec<live::Poses>) {
        let (t, kind) = (self.t, self.kind);
        let from = self.eased; for (e, to) in self.eased.iter_mut().zip(self.set) { *e += (to - *e) * 0.08; } let set = self.eased; let at = |k: u32| std::array::from_fn(|i| from[i] + (set[i] - from[i]) * k as f32 / live::STEPS as f32);
        let Some(l) = &mut self.live else { return Default::default() };
        let wind = if kind == 2 { v3(-set[1], 0.0, 0.0) } else { v3(-set[2] * (1.0 + 0.35 * (t * 2.3).sin() + 0.2 * (t * 5.9).sin()), set[2] * 0.3 * (t * 1.7).sin(), 0.0) };
        l.set.wind = softcore_gpu::up([wind.x, wind.y, wind.z]);
        let g = self.world.gravity;
        l.set.down = softcore_gpu::up([g.x, g.y, g.z]);
        let rigids = &self.world.rigids;
        let (d, hubs) = (&self.design, &self.hubs);
        let mut out: Vec<live::Poses> = (0..=live::STEPS).map(|k| {
            let mut r = rigids.clone();
            let t = t + k as f32 / live::RATE;
            if k > 0 && kind == 2 { self.speed = d.speed(&at(k), t, self.speed); self.beat += self.speed / live::RATE; }
            if kind == 2 { d.drive(&mut r, hubs, t, self.beat, &at(k)) } else { drive(kind, &mut r, t, &at(k)) }
            live::poses(&r)
        }).collect();
        l.reach_out(&mut out);
        let settings = l.set;
        self.t = t + live::STEPS as f32 / live::RATE;
        if kind == 2 { self.design.drive(&mut self.world.rigids, &self.hubs, self.t, self.beat, &set) } else { drive(kind, &mut self.world.rigids, self.t, &set) }
        (settings, out)
    }
    /// What to write for the next frame.
    pub fn next(&mut self) { let (_, poses) = self.ahead(); if let Some(l) = &mut self.live { l.next(&poses); } }
    /// The card is done with a frame.
    pub fn took(&mut self) { if let Some(x) = self.live.as_mut().and_then(|l| l.places()) { self.took_from(x); } }
    pub fn took_from(&mut self, x: Vec<softcore_gpu::P>) {
        let Some(l) = &mut self.live else { return };
        l.took(x, &mut self.world);
        let points = self.world.cloths.iter().map(|c| c.fabric_points).sum::<usize>() as f32;
        if self.kind == 2 && self.design.motion == Motion::Blown { self.speed = design::blown(self.speed, l.twist, self.lazy); }
        self.stats = if self.kind == 2 { [l.air.x, l.air.z, points, if self.design.motion == Motion::Flap { design::stroke(&self.eased) * 180.0 / PI } else { self.speed * 60.0 }] } else { [points, l.fastest * 1e3, 0.0, 0.0] };
        self.show();
    }
    pub fn show(&mut self) {
        self.verts.clear();
        for (s, _) in &self.skins { self.world.pose(s, &mut self.verts); }
        Mesh::normals(&self.verts, &self.tris, &mut self.normals);
    }
    pub fn handle(&self, v: usize) -> Option<Grip> {
        let (s, n) = self.skins.iter().rev().find(|(_, n)| *n <= v)?;
        self.world.handle(s, v - n)
    }
}

fn drive(kind: u32, r: &mut [Rigid], t: f32, set: &[f32; 6]) {
    match kind { 0 => drive_arm(r, t, set), 1 => drive_gripper(r, t, set), 3 => drive_lever(r, t, set), 4 => drive_lamp(r, t, set), _ => {} }
}
fn drive_arm(r: &mut [Rigid], t: f32, set: &[f32; 6]) {
    let go = ease((t - 2.2) / 1.5);
    let a = set[3] * TAU * 0.25 * (t - 2.2).max(0.0);
    let (yaw, up, elbow) = (0.5 * (a * 0.6).sin() * go, 0.35 + 0.55 * a.sin() * go, 1.25 + 0.75 * (a * 1.3).sin() * go);
    let turn = Quat::turn(V3::Z, yaw);
    let (q1, q2) = (turn.times(Quat::turn(V3::Y, up)), turn.times(Quat::turn(V3::Y, up + elbow)));
    let shoulder = v3(0.0, 0.0, 0.29);
    let joint = shoulder + q1.rot(V3::Z * 0.26);
    r[2].q = q1; r[2].pos = shoulder.lerp(joint, 0.5);
    r[3].q = q2; r[3].pos = joint + q2.rot(V3::Z * 0.12);
    // both ends start where the hose was modeled and travel to their fittings
    let len = set[0] * 1e-3;
    let from = Quat::turn(V3::Y, PI / 2.0);
    let k = ease((t - 0.5) / 1.6);
    let lift = V3::Y * (-0.10 * (k * PI).sin());
    r[4].pos = v3(-len / 2.0, -0.24, 0.16).lerp(turn.rot(v3(-0.02, -0.062, 0.09)), k) + lift;
    r[4].q = from.blend(turn, k);
    r[5].pos = v3(len / 2.0, -0.24, 0.16).lerp(joint + q2.rot(v3(0.0, -0.045, 0.19)), k) + lift;
    r[5].q = from.blend(q2, k).times(Quat::turn(V3::Z, set[2] * PI / 180.0 * k));
}

fn drive_gripper(r: &mut [Rigid], t: f32, set: &[f32; 6]) {
    let t = t % 9.0;
    let shut = ease((t - 0.8) / 1.0) - ease((t - 7.6) / 0.8);
    let up = ease((t - 2.1) / 1.2) - ease((t - 6.0) / 1.3);
    let reach = match set[1] as u32 { 0 => 0.027, 1 => 0.023, _ => 0.0265 };
    let shake = 0.02 * ((t - 3.4) * 9.0).sin() * (ease((t - 3.4) / 0.3) - ease((t - 5.4) / 0.3));
    let at = v3(shake, 0.0, 0.07 * up);
    r[3].pos = v3(0.0, 0.0, 0.128) + at;
    for (k, s) in [(4, 1.0f32), (5, -1.0)] {
        let x = 0.045 + (reach - set[0] * 1e-3 - 0.045) * shut;
        r[k].pos = v3(s * (x + 0.018), 0.0, 0.108) + at;
    }
}

/// Where the boot starts, how long it is, and the middle of the ball joint in it.
const BOOT_AT: f32 = 0.024;
const BOOT_LONG: f32 = 0.0612;
const BALL: f32 = BOOT_AT + BOOT_LONG / 2.0;
const BOOT_SIDES: usize = 56;
/// The boot as it is modeled, straight, from the origin.
pub fn boot_mesh() -> Mesh { Mesh::bellows(0.014, 0.0016, 0.003, 8, 0.0014, 0.005, BOOT_SIDES) }

/// The lever swings from side to side, each swing starting and stopping sharply, and wanders a
/// little out of the plane.
fn drive_lever(r: &mut [Rigid], t: f32, set: &[f32; 6]) {
    let beat = (t - 0.6).max(0.0) * 0.55 * set[1];
    let (n, part) = (beat.floor(), beat.fract());
    let side = |n: f32| if n <= 0.0 { 0.0 } else if n as i32 % 2 == 1 { 1.0 } else { -1.0 };
    let swing = side(n) + (side(n + 1.0) - side(n)) * ease(part / 0.45);
    let turn = |x: f32| x * PI / 180.0;
    let lean = Quat::turn(V3::Z, 0.35 * (beat * 0.9).sin() * swing.abs());
    r[2].q = lean.times(Quat::turn(V3::Y, turn(set[0]) * swing)).times(lean.conj()).times(Quat::turn(V3::Z, turn(set[2]) * swing));
}

/// The lamp's hinge, the lower pin from there, where the arm's pin is along it, how thick the
/// pins are and how far to the side the springs hang.
const HINGE: V3 = v3(0.0, 0.0, 0.082);
const HORN: V3 = v3(-0.030, 0.0, 0.016);
const ARM_PIN: f32 = 0.118;
const PIN: f32 = 0.0016;
const SIDE: f32 = 0.0165;
/// The spring: its wire, and from its middle to where a pin pulls in its hook, m.
const SPRING: (f32, f32) = (0.0008, 0.04352);
/// The spring as it is modeled, relaxed, and how far from its middle a pin pulls.
pub fn spring_mesh() -> (Mesh, f32) { Mesh::spring(SPRING.0, 0.006, 0.0011, 60, 8) }

/// The arm's angle: it swings, each swing stopping sharply.
fn lamp_angle(t: f32, set: &[f32; 6]) -> f32 {
    let beat = (t - 1.6).max(0.0) * 0.6 * set[1];
    let (n, part) = (beat.floor(), beat.fract());
    let side = |n: f32| if n <= 0.0 { 0.0 } else if n as i32 % 2 == 1 { 1.0 } else { -1.0 };
    let swing = side(n) + (side(n + 1.0) - side(n)) * ease(part / 0.35);
    (45.0 + set[0] * swing) * PI / 180.0
}
/// Where a spring's two ends are: the lower on its pin, the upper on its way (`go` from 0 to 1)
/// from where the relaxed spring has it to the arm's pin. Both look along the spring.
fn spring_ends(angle: f32, go: f32) -> [(V3, Quat); 2] {
    let (low, top) = (HINGE + HORN, HINGE + v3(angle.cos(), 0.0, angle.sin()) * ARM_PIN);
    let way = (top - low).unit();
    let turned = Quat::turn(V3::Y, -way.z.atan2(way.x)).times(Quat { v: v3(0.5, 0.5, 0.5), w: 0.5 });
    let start = low - way * PIN;
    [(start, turned), ((start + way * (2.0 * SPRING.1)).lerp(top + way * PIN, go), turned)]
}
fn drive_lamp(r: &mut [Rigid], t: f32, set: &[f32; 6]) {
    let a = lamp_angle(t, set);
    r[1].q = Quat::turn(V3::Y, -a);
    let ends = spring_ends(a, ease((t - 0.4) / 0.9));
    for (k, s) in [(2, 1.0f32), (4, -1.0)] { for e in 0..2 {
        r[k + e].pos = ends[e].0 + V3::Y * (s * SIDE);
        r[k + e].q = ends[e].1;
    } }
}

/// About how many points a design's canvas is laid out with, whatever its size, unless the graphics card cannot keep up with that.
pub const POINTS: f32 = 2200.0;

thread_local! { static APP: RefCell<Option<Scene>> = const { RefCell::new(None) }; }
fn with<R: Default>(f: impl FnOnce(&mut Scene) -> R) -> R { APP.with(|a| a.borrow_mut().as_mut().map(f).unwrap_or_default()) }
#[no_mangle] pub extern "C" fn start(kind: u32, a: f32, b: f32, c: f32, d: f32) { APP.with(|s| *s.borrow_mut() = Some(Scene::new(kind, [a, b, c, d, 0.0, 0.0]))); }
// the board: the page asks for room for so many numbers, writes the design there, has it checked and starts it
thread_local! { static BOARD: RefCell<Vec<f32>> = const { RefCell::new(vec![]) }; }
fn drawn() -> Option<Design> { BOARD.with(|b| Design::read(&b.borrow())) }
#[no_mangle] pub extern "C" fn board(n: usize) -> usize { BOARD.with(|b| { let mut b = b.borrow_mut(); b.clear(); b.resize(n.min(1 << 16), 0.0); b.as_ptr() as usize }) }
#[no_mangle] pub extern "C" fn sample(which: usize) -> usize { BOARD.with(|b| { let mut b = b.borrow_mut(); *b = Design::sample(which).write(); b.len() }) }
#[no_mangle] pub extern "C" fn drawing() -> usize { BOARD.with(|b| b.borrow().as_ptr() as usize) }
#[no_mangle] pub extern "C" fn trouble() -> u32 { drawn().map_or(1, |d| d.trouble()) }
#[no_mangle] pub extern "C" fn fly(points: f32) { if let Some(d) = drawn() { if d.trouble() == 0 { APP.with(|s| *s.borrow_mut() = Some(Scene::of(d, points.clamp(200.0, POINTS)))); } } }
/// How high the design's middle is, how far it reaches from there, m, what it weighs, kg, and the spacing of its grid, m.
#[no_mangle] pub extern "C" fn about(i: usize) -> f32 { with(|s| [s.design.high(), s.design.reach(), s.heavy, s.world.cloths.first().map_or(0.0, |c| c.step[0])][i.min(3)]) }
#[no_mangle] pub extern "C" fn frame() { with(|s| s.frame()) }
#[no_mangle] pub extern "C" fn part() -> u32 { with(|s| s.one_step() as u32) }
#[no_mangle] pub extern "C" fn time() -> f32 { with(|s| s.t) }
#[no_mangle] pub extern "C" fn show() { with(|s| s.show()) }
#[no_mangle] pub extern "C" fn set(i: usize, v: f32) { with(|s| {
    s.set[i] = v;
    if s.kind == 1 && i == 2 { let f = s.free; s.world.rigids[f].friction = v; }
}) }
#[no_mangle] pub extern "C" fn count(what: u32) -> usize { with(|s| match what { 0 => s.verts.len(), 1 => s.tris.len() * 3, 2 => s.world.sizes()[2], 3 => s.world.sizes()[0], _ => s.world.sizes()[1] }) }
#[no_mangle] pub extern "C" fn data(what: u32) -> usize { with(|s| match what { 0 => s.verts.as_ptr() as usize, 1 => s.normals.as_ptr() as usize, 2 => s.colours.as_ptr() as usize, 4 => s.weave.as_ptr() as usize, _ => s.tris.as_ptr() as usize }) }
#[no_mangle] pub extern "C" fn stat(i: usize) -> f32 { with(|s| s.stats[i]) }
#[no_mangle] pub extern "C" fn down(x: f32, y: f32, z: f32) { with(|s| s.world.gravity = v3(x, y, z) * 9.81) }
#[no_mangle] pub extern "C" fn grab(v: usize) -> u32 { with(|s| {
    let h = s.handle(v);
    if let Some(l) = &mut s.live { return l.grab(h, &s.world) as u32; }
    s.world.grab = h.map(|h| (h, s.world.held_at(h)));
    h.is_some() as u32
}) }
#[no_mangle] pub extern "C" fn drag(x: f32, y: f32, z: f32) { with(|s| { if let Some(l) = &mut s.live { l.drag(v3(x, y, z)); } if let Some(g) = &mut s.world.grab { g.1 = v3(x, y, z); } }) }
#[no_mangle] pub extern "C" fn release() { with(|s| { if let Some(l) = &mut s.live { l.release(); } s.world.grab = None; }) }
// a scene on the graphics card: see live.rs for what these lists say
#[no_mangle] pub extern "C" fn load(half: u32, shared: u32) -> usize { with(|s| s.live.as_mut().map_or(0, |l| { l.load(half != 0, shared as usize); l.said.as_ptr() as usize })) }
#[no_mangle] pub extern "C" fn next() -> usize { with(|s| { s.next(); s.live.as_ref().map_or(0, |l| l.said.as_ptr() as usize) }) }
#[no_mangle] pub extern "C" fn back() -> usize { with(|s| s.live.as_ref().map_or(0, |l| l.back.as_ptr() as usize)) }
#[no_mangle] pub extern "C" fn took() { with(|s| s.took()) }
