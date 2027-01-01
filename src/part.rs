//! A soft part as an application uses it. In go the straight part's mesh, what it is made of and
//! which of its triangles are held; it is measured once ([`Straight::measure`], seconds, away from
//! the window). After that [`Soft`] runs it live: in go the places of what holds it, out comes the
//! bent mesh.
//!
//! A hold is told as the place **the whole straight part would have if that hold alone held it**.
//! So an application needs to know nothing about ends, axes or lengths: with every hold at one
//! place the part is straight, and it bends by as much as they differ.
//!
//! It touches the stiff parts it is given ([`Soft::among`]), each by its own mesh. It gives way to
//! them; they never do.
use crate::fine::{thickness, Fine, Measured, P3};
use crate::math::Turn;
use crate::{Mesh, Quat, Rigid, Skin, Solid, World, V3};
use std::collections::HashMap;
use std::sync::Arc;

/// What a part is made of: Young's modulus (Pa), Poisson's ratio, density (kg/m³).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stuff { pub young: f64, pub poisson: f64, pub density: f64 }

/// Where a part sits: turned, then moved (m).
pub type Place = (Quat, V3);

/// Why a part cannot be made soft.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cannot {
    /// The mesh holds no space.
    Hollow,
    /// Nothing holds it.
    Loose,
    /// It is held in more places than two.
    Many,
    /// No way through the material leads from one hold to the other, or they meet.
    Apart,
}
impl std::fmt::Display for Cannot {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str(match self {
            Cannot::Hollow => "the part's surface does not close around any material",
            Cannot::Loose => "nothing holds the part",
            Cannot::Many => "a soft part can be held in two places at most",
            Cannot::Apart => "there is no soft length between the two places that hold the part",
        })
    }
}
impl std::error::Error for Cannot {}

/// A part measured straight. It stays true while the part's shape, material and held faces do.
pub struct Straight {
    made: Measured,
    /// The mesh to show: the part's own, cut fine enough to bend, and the triangle each is from.
    mesh: Mesh, from: Vec<u32>, fine: f32,
    /// Its vertices by where they are.
    at: HashMap<[u32; 3], u32>,
    size: f32,
}

fn key(p: V3) -> [u32; 3] { [p.x, p.y, p.z].map(|a| (a + 0.0).to_bits()) }

/// The distance from `p` to a triangle, squared.
fn apart(p: P3, t: &[P3; 3]) -> f64 {
    let sub = |a: P3, b: P3| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let dot = |a: P3, b: P3| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let (u, v, w) = (sub(t[1], t[0]), sub(t[2], t[0]), sub(p, t[0]));
    let (uu, uv, vv, wu, wv) = (dot(u, u), dot(u, v), dot(v, v), dot(w, u), dot(w, v));
    let det = uu * vv - uv * uv;
    let (a, b) = ((vv * wu - uv * wv) / det, (uu * wv - uv * wu) / det);
    if det > 0.0 && a >= 0.0 && b >= 0.0 && a + b <= 1.0 { return (dot(w, w) - a * wu - b * wv).max(0.0); }
    (0..3).map(|k| {
        let (a, b) = (t[k], t[(k + 1) % 3]);
        let (e, r) = (sub(b, a), sub(p, a));
        let s = (dot(r, e) / dot(e, e).max(1e-300)).clamp(0.0, 1.0);
        let d = [r[0] - s * e[0], r[1] - s * e[1], r[2] - s * e[2]];
        dot(d, d)
    }).fold(f64::INFINITY, f64::min)
}

impl Straight {
    /// Measures `mesh` (closed, meters, as the part was modeled). `held` has, for each place that
    /// holds it, the triangles held there. About `cubes` cubes fill it: 10,000 is quick, 30,000
    /// closer to the real stiffness.
    pub fn measure(mesh: &Mesh, stuff: Stuff, held: &[Vec<u32>], cubes: f64) -> Result<Straight, Cannot> {
        if held.is_empty() { return Err(Cannot::Loose); }
        if held.len() > 2 { return Err(Cannot::Many); }
        let wall = 2.0 * thickness(mesh);
        if !(wall > 0.0 && wall.is_finite()) { return Err(Cannot::Hollow); }
        let p = |v: V3| [v.x as f64, v.y as f64, v.z as f64];
        let size = Fine::size_for(mesh, cubes);
        // a corner of a cube is held when it is within a cube of the held skin
        let skins: Vec<HashMap<[i32; 3], Vec<[P3; 3]>>> = held.iter().map(|some| {
            let mut near: HashMap<[i32; 3], Vec<[P3; 3]>> = HashMap::new();
            for t in some.iter().filter_map(|t| mesh.tris.get(*t as usize)) {
                let t = t.map(|i| p(mesh.verts[i as usize]));
                let of = |k: usize, far: f64, pick: fn(f64, f64) -> f64| ((t.iter().map(|q| q[k]).reduce(pick).unwrap_or(0.0) + far) / (4.0 * size)).floor() as i32;
                let (lo, hi) = ([0, 1, 2].map(|k| of(k, -size, f64::min)), [0, 1, 2].map(|k| of(k, size, f64::max)));
                for x in lo[0]..=hi[0] { for y in lo[1]..=hi[1] { for z in lo[2]..=hi[2] { near.entry([x, y, z]).or_default().push(t); } } }
            }
            near
        }).collect();
        let who = |q: P3| {
            let k = q.map(|a| (a / (4.0 * size)).floor() as i32);
            let far = skins.iter().map(|s| s.get(&k).map_or(f64::INFINITY, |some| some.iter().map(|t| apart(q, t)).fold(f64::INFINITY, f64::min)));
            let best = far.enumerate().min_by(|a, b| a.1.total_cmp(&b.1));
            match best { Some((i, d)) if d < (0.9 * size).powi(2) => i as u8 + 1, _ => 0 }
        };
        let fine = (2.5 * wall) as f32;
        let (shown, from) = mesh.clone().refined_from(fine);
        let mut normals = vec![];
        Mesh::normals(&shown.verts, &shown.tris, &mut normals);
        let skin: Vec<(P3, P3)> = shown.verts.iter().zip(&normals).map(|(v, n)| (p(*v), p(*n))).collect();
        let full = Fine::new(mesh, size, stuff.young, stuff.poisson, stuff.density, who);
        if full.cubes.is_empty() { return Err(Cannot::Hollow); }
        if !full.end.contains(&1) || (held.len() == 2 && !full.end.contains(&2)) || !(full.path > size && full.path.is_finite()) { return Err(Cannot::Apart); }
        let made = full.measure(48, &skin);
        let at = shown.verts.iter().enumerate().map(|(i, v)| (key(*v), i as u32)).collect();
        let (lo, hi) = shown.bounds();
        Ok(Straight { made, mesh: shown, from, fine, at, size: (hi - lo).len() })
    }
    /// A straight round wire along x, from 0 to `length` (m), held at both its ends. Nothing has to be
    /// measured: its stiffness is known from its diameter, so it is ready at once.
    pub fn wire(diameter: f32, length: f32, stuff: Stuff) -> Result<Straight, Cannot> {
        if !(diameter > 0.0 && length > 0.0 && diameter.is_finite() && length.is_finite()) { return Err(Cannot::Hollow); }
        let (sides, rings) = (16, 3 * WIRE);
        let path: Vec<V3> = (0..=rings).map(|i| V3::X * (length * i as f32 / rings as f32)).collect();
        let mesh = Mesh::wire(&path, 0.5 * diameter, sides);
        let wall = 2.0 * thickness(&mesh);
        let made = Measured::wire(f64::from(diameter), f64::from(length), [stuff.young, stuff.poisson, stuff.density], WIRE, &mesh);
        let from = (0..mesh.tris.len() as u32).collect();
        let at = mesh.verts.iter().enumerate().map(|(i, v)| (key(*v), i as u32)).collect();
        let (lo, hi) = mesh.bounds();
        Ok(Straight { made, fine: (2.5 * wall) as f32, at, size: (hi - lo).len(), mesh, from })
    }
    /// The triangles of the shown mesh, and the one of the part's own mesh each is a piece of.
    pub fn triangles(&self) -> (&[[u32; 3]], &[u32]) { (&self.mesh.tris, &self.from) }
    /// The shown mesh, straight.
    pub fn mesh(&self) -> &Mesh { &self.mesh }
    /// The vertices of the shown mesh along a line drawn on the straight part (an edge of it), or
    /// nothing where the line leaves the mesh.
    pub fn line(&self, points: &[V3]) -> Option<Vec<u32>> {
        fn walk(me: &Straight, a: V3, b: V3, out: &mut Vec<u32>) -> Option<()> {
            if (b - a).len() > me.fine * 1.0001 { let m = (a + b) * 0.5; walk(me, a, m, out)?; return walk(me, m, b, out); }
            out.push(*me.at.get(&key(b))?);
            Some(())
        }
        let mut out = vec![*self.at.get(&key(*points.first()?))?];
        for w in points.windows(2) { walk(self, w[0], w[1], &mut out)?; }
        Some(out)
    }
    /// Where the vertices of a bent mesh worked out for the places `from` are with the holds at `to`,
    /// where they have gone since: each vertex goes with the holds beside it. For a picture drawn a
    /// moment after the solve, so that the part never comes off what holds it.
    pub fn carried(&self, verts: &[V3], from: &[Place], to: &[Place]) -> Vec<V3> {
        let go: Vec<Place> = from.iter().zip(to).map(|(a, b)| { let q = b.0.times(a.0.conj()).unit(); (q, b.1 - q.rot(a.1)) }).collect();
        let last = (self.made.mid.len() - 1) as f32;
        if go.iter().all(|g| g.1.len() < 1e-7 && g.0.v.len() < 1e-7) { return verts.to_vec(); }
        let go: Vec<(Turn, V3)> = go.iter().map(|g| (Turn::of(g.0), g.1)).collect();
        let (Some(a), Some(b)) = (go.first(), go.get(1).or(go.first())) else { return verts.to_vec() };
        verts.iter().zip(&self.made.verts).map(|(v, (j, s, ..))| {
            let by = |(turn, by): &(Turn, V3)| turn.rot(*v) + *by;
            by(a).lerp(by(b), (*j as f32 + *s as f32) / last)
        }).collect()
    }
    /// How many cubes filled it.
    pub fn cubes(&self) -> usize { self.made.cubes }
}

/// The slices of a round wire: with 48 the middle of a loop of 25 mm is within 0.1 mm of where these have it.
const WIRE: usize = 16;
/// Small steps in a sixtieth of a second.
const STEPS: usize = 16;
/// The longest a soft part is run for in one go: a stall of the application is not made up for.
const MOST: f32 = 1.0 / 30.0;

/// How many times as strong as the part a hand is, and how far it takes a place of it at most, in
/// lengths of the way from there to the nearest end that is held.
const STRONG: f64 = 4.0;
const FAR: f64 = 1.0;

/// A part run live.
pub struct Soft {
    pub part: Arc<Straight>,
    /// What holds it, then the other stiff parts it can touch.
    world: World, held: usize, skin: Skin,
    /// For how long it has been still, s.
    still: f32,
    /// Whether it has been where its holds have it: until then it touches nothing. And whether on its
    /// way there it has been along the line between its ends.
    there: bool, along: bool,
    /// What a hand has hold of and pulls to where, and whether that is news.
    hand: Option<(usize, V3)>, news: bool,
    /// What it said it would do to its holds in the step to come, and how much more it did in the last.
    said: Option<crate::chain::Lean>, more: [[f64; 6]; 2],
}
/// The longest step in which what holds a soft part can be solved with it, s.
pub const STEP: f64 = 1.0 / (60 * STEPS) as f64;
/// What a soft part does to each of its two holds in a step: the force and moment (N, N m, about the
/// hold's own origin) were they where they were guessed to be after it, and how much less for each
/// move and turn (m, rad) of either from there. Its own weight and swing are in it.
#[derive(Clone, Copy, Debug)]
pub struct Lean { pub force: [[f64; 6]; 2], pub stiff: [[[[f64; 6]; 6]; 2]; 2] }
impl Soft {
    /// The part straight, where its first hold has it, with nothing around it. The other holds
    /// start there too, and go to their own places from the first [`Soft::go`] on.
    pub fn new(part: Arc<Straight>, first: Place, holds: usize) -> Soft { Soft::among(part, first, &vec![None; holds], &[]) }
    /// The same among stiff parts it can touch. `holds` has for each hold the shape of the part that
    /// holds it, in the coordinates of the straight part as that hold has it; `others` the shapes
    /// of stiff parts that do not hold it, each in its own.
    pub fn among(part: Arc<Straight>, first: Place, holds: &[Option<Arc<Solid>>], others: &[Arc<Solid>]) -> Soft {
        let mut world = World::new();
        for shape in holds.iter().cloned().chain(others.iter().cloned().map(Some)) {
            let mut r = Rigid::driven(first.1, V3::ZERO, 0.0).ghost();
            (r.q, r.shape) = (first.0, shape);
            world.add_part(r);
        }
        let ends = [0, 1].map(|e| (e < holds.len()).then_some(e));
        let skin = world.add_chain(part.made.clone(), first, ends);
        Soft { part, world, held: holds.len(), skin, still: 0.0, there: false, along: false, hand: None, news: false, said: None, more: [[0.0; 6]; 2] }
    }
    /// Until it is where its holds have it, it falls that way (not down): a slack part comes to bow to
    /// that side, where two are the same to it.
    pub fn bow(&mut self, way: V3) { if !self.there && way.len() > 0.0 { self.world.gravity = way.unit() * self.world.gravity.len(); } }
    /// The middle of the end that hold `e` has, in the straight part's coordinates.
    fn end(&self, e: usize) -> V3 {
        let mid = &self.part.made.mid;
        let p = if e == 0 { mid.iter().next() } else { mid.iter().last() };
        p.map_or(V3::ZERO, |p| V3 { x: p[0] as f32, y: p[1] as f32, z: p[2] as f32 })
    }
    /// Where the second hold is to be first on the way to `to`: at its place, along the line between the
    /// ends. From there it turns to how it is held. A part that comes straight back could else turn
    /// either way round, and one of the two winds it up.
    fn halfway(&self, to: &[Place]) -> Option<Place> {
        let (a, b, near, far) = (to.first()?, to.get(1).filter(|_| self.held > 1)?, self.end(0), self.end(1));
        let at = b.0.rot(far) + b.1;
        let line = at - (a.0.rot(near) + a.1);
        if line.len() < 1e-2 * self.part.size { return None; }
        let q = Quat::between(a.0.rot(far - near), line).times(a.0);
        Some((q, at - q.rot(far)))
    }
    /// `seconds` go by, in which what holds it, and then the other parts, go to `to`. Whether it
    /// still moves.
    pub fn go(&mut self, to: &[Place], seconds: f32) -> bool {
        let seconds = seconds.clamp(0.0, MOST);
        // the others count once it is there, so until then they need no way of their own
        if !self.there { for (r, b) in self.world.rigids.iter_mut().zip(to).skip(self.held) { (r.q, r.pos) = *b; } }
        let from: Vec<Place> = self.world.rigids.iter().map(|r| (r.q, r.pos)).collect();
        let mut aims = to.to_vec();
        match self.halfway(to).filter(|_| !self.along) {
            Some(h) => { aims[1] = h; self.along = !self.behind(&aims); }
            None => self.along = true,
        }
        // a jump is walked: a quarter of the part's size in a sixtieth of a second at most, each hold
        // turning about the end it has
        let most = 0.25 * self.part.size * seconds * 60.0;
        let next: Vec<Place> = from.iter().zip(&aims).enumerate().map(|(e, (a, b))| {
            let end = if e < self.held { self.end(e) } else { V3::ZERO };
            let (now, then) = (a.0.rot(end) + a.1, b.0.rot(end) + b.1);
            let (way, turn) = ((then - now).len(), 2.0 * b.0.times(a.0.conj()).v.len().min(1.0).asin());
            let part = (most / way.max(1e-9)).min(0.2 * seconds * 60.0 / turn.max(1e-9));
            if part >= 1.0 { return *b; }
            let q = a.0.blend(b.0, part);
            (q, now.lerp(then, part) - q.rot(end))
        }).collect();
        let moved = from.iter().zip(&next).any(|(a, b)| (b.1 - a.1).len() > 1e-6 * self.part.size || (b.0.times(a.0.conj())).v.len() > 1e-6);
        let moved = std::mem::take(&mut self.news) || moved;
        if !moved && self.still > 0.4 { return false; }
        let n = ((seconds * 60.0 * STEPS as f32).ceil() as usize).max(1);
        for k in 1..=n {
            let s = k as f32 / n as f32;
            self.world.step(seconds / n as f32, |r| for (r, (a, b)) in r.iter_mut().zip(from.iter().zip(&next)) { r.pos = a.1.lerp(b.1, s); r.q = a.0.blend(b.0, s); });
        }
        if !self.there && !self.behind(to) {
            self.there = true;
            self.world.gravity = World::new().gravity;
            for r in &mut self.world.rigids { r.collides = r.shape.is_some(); }
            self.world.chains[0].forget();
        }
        let fast = self.world.chains[0].speed();
        // Beyond what it can work out: it starts over straight, free of the hand, rather than be lost.
        if !(fast < 1000.0) {
            let holds: Vec<_> = self.world.rigids.iter().map(|r| r.shape.clone()).collect();
            let others: Vec<_> = holds[self.held..].iter().flatten().cloned().collect();
            *self = Soft::among(self.part.clone(), to.first().copied().unwrap_or(from[0]), &holds[..self.held], &others);
            return true;
        }
        self.still = if moved || !self.calm() { 0.0 } else { self.still + seconds };
        true
    }
    /// What it will do to its holds in the next step of `h` seconds ([`STEP`] at most, twice that if it is a
    /// wire known by its diameter), were they at
    /// `guess` after it. Solve what holds it together with this, then say with [`Soft::follow`] where
    /// they went.
    pub fn lean(&mut self, guess: &[Place], h: f64) -> Lean {
        let held = self.held;
        let said = self.world.lean(0, h as f32, |r| for (r, b) in r[..held].iter_mut().zip(guess) { (r.q, r.pos) = *b; });
        // from the middle of each end's frame to the origin of what holds it
        let ways: [[[f64; 6]; 6]; 2] = std::array::from_fn(|e| {
            let at = guess.get(e).map_or([0.0; 3], |g| [g.1.x, g.1.y, g.1.z].map(f64::from));
            let arm: [f64; 3] = std::array::from_fn(|a| said.at[e].0[a] - at[a]);
            let mut w = [[0.0; 6]; 6];
            for a in 0..6 { w[a][a] = 1.0; }
            for a in 0..3 { let (b, c) = ((a + 1) % 3, (a + 2) % 3); w[a][3 + b] = arm[c]; w[a][3 + c] = -arm[b]; }
            w
        });
        let force = std::array::from_fn(|e| std::array::from_fn(|a| (0..6).map(|b| ways[e][b][a] * (said.force[e][b] + self.more[e][b])).sum()));
        let stiff = std::array::from_fn(|e| std::array::from_fn(|f| {
            let half: [[f64; 6]; 6] = std::array::from_fn(|a| std::array::from_fn(|b| (0..6).map(|c| said.stiff[e][f][a][c] * ways[f][c][b]).sum()));
            std::array::from_fn(|a| std::array::from_fn(|b| (0..6).map(|c| ways[e][c][a] * half[c][b]).sum()))
        }));
        self.said = Some(said);
        Lean { force, stiff }
    }
    /// The step it was asked about with [`Soft::lean`], with its holds, and then the other parts, gone to `to`.
    pub fn follow(&mut self, to: &[Place], h: f64) {
        self.world.step(h as f32, |r| for (r, b) in r.iter_mut().zip(to) { (r.q, r.pos) = *b; });
        // what it did beyond what it said, as bending is not quite straight: its holds get that in the next step
        if let Some(said) = self.said.take() {
            let [(x, did_x), (y, did_y)] = self.world.chains[0].leant(&said);
            for (e, did) in [did_x, did_y].into_iter().enumerate() {
                self.more[e] = std::array::from_fn(|a| did[a] - said.force[e][a] + (0..6).map(|b| said.stiff[e][0][a][b] * x[b] + said.stiff[e][1][a][b] * y[b]).sum::<f64>());
            }
        }
        self.still = 0.0;
    }
    /// A hand has hold of vertex `v` of the shown mesh and pulls it to a point (m), or lets go. It is
    /// a few times as strong as the part is there, so that a stiff boot comes along as a cable does,
    /// and never pulls harder than moves it there by about as far as the nearest end that is
    /// held is away: however far the pointer goes, nothing is torn. What holds the part feels nothing of it.
    pub fn pull(&mut self, hand: Option<(usize, V3)>) {
        if hand == self.hand { return; }
        self.world.grab = hand.and_then(|(v, to)| Some((self.world.handle(&self.skin, v)?, to)));
        if let Some((v, _)) = hand.filter(|(v, _)| self.hand.is_none_or(|h| h.0 != *v)) {
            let c = &self.world.chains[0];
            self.world.grasp = Some((STRONG / c.give(v).max(1e-9), FAR * c.from_end(v).min(f64::from(self.part.size)) / STRONG));
        }
        (self.hand, self.news) = (hand, true);
    }
    /// Where what holds it is now, on the way to where it was told to go.
    pub fn holds(&self) -> Vec<Place> { self.world.rigids[..self.held].iter().map(|r| (r.q, r.pos)).collect() }
    /// Whether what holds it has not arrived at `to` yet.
    pub fn behind(&self, to: &[Place]) -> bool {
        self.world.rigids[..self.held].iter().zip(to).any(|(r, b)| (b.1 - r.pos).len() > 1e-3 * self.part.size || b.0.times(r.q.conj()).v.len() > 1e-3)
    }
    /// The same as [`Soft::go`], touching nothing: to see what contact changes.
    pub fn drift(&mut self, to: &[Place], seconds: f32) -> bool { self.there = true; self.go(to, seconds) }
    /// How deep any point of the shown mesh is in stiff part `k` (the holds first), m.
    pub fn deepest_in(&self, k: usize) -> f32 {
        let mut verts = vec![];
        self.world.pose(&self.skin, &mut verts);
        self.world.rigids.get(k).filter(|r| r.shape.is_some()).map_or(0.0, |r| verts.iter().map(|v| -r.distance(*v).0).fold(0.0, f32::max))
    }
    /// Whether nothing of it goes faster than a fiftieth of its size in a second, too slow to be seen.
    pub fn calm(&self) -> bool { self.speed() <= f64::from(0.02 * self.part.size) }
    /// How fast its fastest slice goes, m/s.
    pub fn speed(&self) -> f64 { self.world.chains[0].speed() }
    /// The bent mesh, vertex for vertex that of [`Straight::triangles`].
    pub fn shape(&self, verts: &mut Vec<V3>, normals: &mut Vec<V3>) {
        verts.clear();
        self.world.pose(&self.skin, verts);
        Mesh::normals(verts, &self.part.mesh.tris, normals);
    }
    /// The force with which the part pushes on what holds it first, in the assembly's axes, N.
    pub fn force(&self) -> V3 { let f = self.world.chains[0].carried(0).1; crate::v3(f[0] as f32, f[1] as f32, f[2] as f32) }
}
