//! A design as it is drawn on the board: a flat piece of canvas, the battens on it and what holds it; how often it is
//! repeated, and what moves it. All the Canvas scene knows comes from here, also the wings it opens with.
//!
//! The board is looked at from above with the front up: x to the right, y forward, about the middle that everything turns
//! or flaps about. On the wire and on the board lengths are in mm and angles in degrees; in here in meters and radians.
use softcore::math::*;
use crate::ease;
use softcore::{Batten, Mesh, Rigid};
use std::f32::consts::{PI, TAU};

/// Woods along their grain: Young's modulus, Pa, and density, kg/m³.
pub const WOODS: [(f32, f32); 4] = [softcore::cloth::ASH, (10.8e9, 430.0), (15.0e9, 700.0), (3.4e9, 160.0)];

/// What drives it: nothing, a motor that flaps it or turns it, or the wind.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motion { Still, Flap, Turn, Blown }
/// How often the piece is there: as drawn, mirrored, or so many times around the middle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Copies { One, Pair, Around(u32) }
/// A batten on the board, its section and which of the [`WOODS`] it is.
#[derive(Clone, Copy, Debug)]
pub struct Strip { pub ends: [[f32; 2]; 2], pub wide: f32, pub thick: f32, pub wood: usize }
/// A round clamp: all that lies in it moves with the hub.
#[derive(Clone, Copy, Debug)]
pub struct Hold { pub at: [f32; 2], pub r: f32 }
#[derive(Clone, Debug)]
pub struct Design {
    pub copies: Copies, pub motion: Motion, pub fabric: usize,
    /// Beats or turns a second, how far it flaps to each side, how fast the wind blows, how far the board is raised from lying
    /// flat to facing the wind.
    pub rate: f32, pub stroke: f32, pub wind: f32, pub tilt: f32,
    /// How much wider the canvas between two battens is cut than they are apart, and how far a turn about the middle climbs.
    pub slack: f32, pub rise: f32,
    /// The outline: its corners, and how far the edge to the next one bows to its left.
    pub corners: Vec<[f32; 3]>, pub strips: Vec<Strip>, pub holds: Vec<Hold>,
}

fn sub(a: [f32; 2], b: [f32; 2]) -> [f32; 2] { [a[0] - b[0], a[1] - b[1]] }
fn dot(a: [f32; 2], b: [f32; 2]) -> f32 { a[0] * b[0] + a[1] * b[1] }
fn cross(a: [f32; 2], b: [f32; 2]) -> f32 { a[0] * b[1] - a[1] * b[0] }
fn mix(a: [f32; 2], b: [f32; 2], t: f32) -> [f32; 2] { [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t] }
fn far(a: [f32; 2], b: [f32; 2]) -> f32 { (a[0] - b[0]).hypot(a[1] - b[1]) }
/// Whether two lines cross between their ends.
fn meet(a: [f32; 2], b: [f32; 2], c: [f32; 2], d: [f32; 2]) -> bool {
    let (r, s) = (sub(b, a), sub(d, c)); cross(r, sub(c, a)) * cross(r, sub(d, a)) < 0.0 && cross(s, sub(a, c)) * cross(s, sub(b, c)) < 0.0
}
fn within(p: [f32; 2], ring: &[[f32; 2]]) -> bool { sides(ring).filter(|(a, b)| (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1])).count() % 2 == 1 }
fn sides(ring: &[[f32; 2]]) -> impl Iterator<Item = ([f32; 2], [f32; 2])> + '_ { (0..ring.len()).map(|i| (ring[i], ring[(i + 1) % ring.len()])) }

impl Design {
    /// What the page starts from: wings, an aerial screw, a mill, a jellyfish, a sail, and an empty piece.
    pub fn sample(which: usize) -> Design {
        let round = |r: f32, a: f32| [r * a.to_radians().cos(), r * a.to_radians().sin()];
        let bow = |r: f32, half: f32| r * (1.0 - half.to_radians().cos());
        let strip = |a: [f32; 2], b: [f32; 2], wide, thick, wood| Strip { ends: [a, b], wide, thick, wood };
        let mut d = Design { copies: Copies::One, motion: Motion::Still, fabric: 3, rate: 0.5, stroke: 30.0, wind: 3.0, tilt: 0.0, slack: 5.0, rise: 0.0, corners: vec![], strips: vec![], holds: vec![] };
        match which {
            0 => {
                let root = [28.0, 0.0]; let fan = [(5.7f32, 560.0f32, 7.0, 3.6, -56.0), (-15.5, 530.0, 5.0, 2.2, -50.0), (-37.8, 440.0, 5.0, 1.9, -40.0), (-61.9, 350.0, 5.0, 1.7, -32.0), (-85.9, 270.0, 5.0, 1.6, 0.0)];
                let at = |r: f32, a: f32| { let p = round(r, a); [(root[0] + p[0]).round(), (root[1] + p[1]).round()] };
                (d.copies, d.motion, d.rate, d.stroke) = (Copies::Pair, Motion::Flap, 1.2, 32.0);
                let p = at(22.0, fan[0].0); d.corners.push([p[0], p[1], 0.0]);
                for f in fan { let p = at(f.1, f.0); d.corners.push([p[0], p[1], f.4]); d.strips.push(strip(root, p, f.2, f.3, 0)); }
                let p = at(22.0, fan[4].0); d.corners.push([p[0], p[1], -7.0]);
                d.holds.push(Hold { at: root, r: 27.0 });
            }
            1 => {
                (d.motion, d.rate, d.wind, d.rise, d.fabric, d.slack) = (Motion::Turn, 1.0, 0.0, 240.0, 1, 3.0);
                for k in 0..=4 { let p = round(300.0, 5.0 + 87.5 * k as f32); d.corners.push([p[0], p[1], if k < 4 { -bow(300.0, 43.75) } else { 0.0 }]); }
                for k in 0..=4 { let p = round(14.0, 355.0 - 87.5 * k as f32); d.corners.push([p[0], p[1], if k < 4 { bow(14.0, 43.75) } else { 0.0 }]); }
                for k in 0..=8 { let a = 6.0 + 43.5 * k as f32; d.strips.push(strip(round(10.0, a), round(298.0, a), 6.0, 3.0, 0)); }
                d.holds.push(Hold { at: [0.0; 2], r: 24.0 });
            }
            2 => {
                (d.copies, d.motion, d.wind, d.tilt, d.slack) = (Copies::Around(8), Motion::Blown, 5.0, 90.0, 6.0);
                let (a, b, c, e) = (round(50.0, 0.0), round(300.0, 0.0), round(255.0, 33.0), round(50.0, 33.0)); d.corners = vec![[a[0], a[1], 0.0], [b[0], b[1], 14.0], [c[0], c[1], 0.0], [e[0], e[1], 0.0]];
                // the front spar is stout and the back one limber: the wind bends that one away, and the sail stands at a slant
                d.strips.push(strip([0.0; 2], [318.0, 0.0], 8.0, 6.0, 0)); d.strips.push(strip([0.0; 2], round(255.0, 32.0), 5.0, 1.8, 0));
                d.holds.push(Hold { at: [0.0; 2], r: 30.0 });
            }
            3 => {
                (d.copies, d.motion, d.rate, d.stroke, d.wind, d.fabric, d.slack) = (Copies::Around(6), Motion::Flap, 0.8, 34.0, 0.0, 0, 6.0);
                let (a, b, c, e) = (round(34.0, -26.0), round(250.0, -24.0), round(250.0, 24.0), round(34.0, 26.0));
                d.corners = vec![[a[0], a[1], 0.0], [b[0], b[1], 14.0], [290.0, 0.0, 14.0], [c[0], c[1], 0.0], [e[0], e[1], 0.0]];
                for (p, q) in [(round(20.0, -23.0), round(248.0, -23.0)), ([20.0, 0.0], [288.0, 0.0]), (round(20.0, 23.0), round(248.0, 23.0))] { d.strips.push(strip(p, q, 4.0, 1.6, 2)); }
                d.holds.push(Hold { at: [0.0; 2], r: 44.0 });
            }
            4 => {
                (d.tilt, d.wind, d.slack) = (90.0, 4.0, 4.0);
                d.corners = vec![[-250.0, -210.0, 0.0], [240.0, -230.0, 22.0], [-90.0, 330.0, 0.0]];
                d.strips.push(strip([-262.0, -249.0], [-78.0, 370.0], 14.0, 9.0, 1));
                d.strips.push(strip([-201.0, -40.0], [118.0, -40.0], 6.0, 2.2, 0)); d.strips.push(strip([-150.0, 130.0], [20.0, 130.0], 6.0, 2.0, 0));
                d.holds = vec![Hold { at: [-226.0, -128.0], r: 14.0 }, Hold { at: [-137.0, 172.0], r: 14.0 }, Hold { at: [234.0, -226.0], r: 8.0 }];
            }
            5 => {
                // the canvas is slit into feathers behind the spar, each on a limber rib of its own
                (d.copies, d.motion, d.rate, d.stroke, d.slack) = (Copies::Pair, Motion::Flap, 1.1, 30.0, 0.0);
                d.corners = vec![[20.0, 30.0, 0.0], [566.0, 42.0, 0.0]]; d.strips.push(strip([8.0, 20.0], [558.0, 34.0], 7.0, 3.6, 0)); let (n, wide) = (7, 78.0);
                for i in 0..n {
                    let (r, last) = (566.0 - wide * i as f32, i + 1 == n); let (l, deep) = (r - wide + 4.0, -120.0 - 110.0 * (PI * ((i as f32 + 1.6) / (n as f32 + 0.8)).min(1.0)).sin());
                    d.corners.extend([[r, deep, 20.0], [l, deep, 0.0]]); if !last { d.corners.extend([[l, -18.0, 0.0], [l - 4.0, -18.0, 0.0]]); }
                    d.strips.push(strip([0.5 * (r + l), 20.0 + 14.0 * (r + l) / 1124.0], [0.5 * (r + l), deep - 14.0], 3.0, 1.3, 0));
                }
                d.holds.push(Hold { at: [20.0, 21.0], r: 18.0 });
            }
            _ => { d.corners = vec![[-150.0, -150.0, 0.0], [150.0, -150.0, 0.0], [150.0, 150.0, 0.0], [-150.0, 150.0, 0.0]]; d.holds = vec![Hold { at: [-144.0, 144.0], r: 10.0 }, Hold { at: [144.0, 144.0], r: 10.0 }]; d.tilt = 90.0; }
        }
        Design::read(&d.numbers()).unwrap_or(d)
    }
    /// Something a person could have drawn, sensible or not.
        pub fn random(d: &mut Dice) -> Design {
        loop {
            let copies = [Copies::One, Copies::Pair, Copies::Around(2 + d.of(7) as u32)][d.of(3)]; let motion = [Motion::Still, Motion::Flap, Motion::Turn, Motion::Blown][d.of(4)]; let size = d.from(0.08, 0.6);
            let (lo, hi) = match copies { Copies::One => (-3.1f32, 3.1f32), Copies::Pair => (-1.45, 1.45), Copies::Around(n) => { let w = 0.94 * std::f32::consts::PI / n as f32; (-w, w) } };
            let (whole, n) = (copies == Copies::One, 3 + d.of(7)); let mut a: Vec<f32> = (0..n).map(|_| d.from(lo, hi)).collect(); a.sort_by(f32::total_cmp);
            let mut corners: Vec<[f32; 3]> = a.iter().map(|a| { let r = size * d.from(0.3, 1.0); [r * a.cos(), r * a.sin(), if d.of(2) == 0 { size * d.from(-0.15, 0.15) } else { 0.0 }] }).collect(); if !whole { corners.push([0.02 * size, 0.0, 0.0]); }
            let strips: Vec<Strip> = (0..d.of(7)).map(|_| { let mut p = |inner: bool| { let (r, a) = (size * if inner { d.from(0.0, 0.3) } else { d.from(0.4, 1.1) }, d.from(lo, hi)); [r * a.cos(), r * a.sin()] }; let ends = [p(true), p(false)]; Strip { ends, wide: d.from(0.002, 0.016), thick: d.from(0.0008, 0.009), wood: d.of(4) } }).collect();
            let mut holds: Vec<Hold> = (0..d.of(3)).map(|_| { let c = corners[d.of(corners.len())]; Hold { at: [c[0], c[1]], r: d.from(0.004, 0.03) } }).collect(); if d.of(5) > 0 { holds.push(Hold { at: [0.0; 2], r: size * d.from(0.06, 0.2) }); }
            let design = Design { copies, motion, fabric: d.of(4), rate: d.from(0.0, 3.0), stroke: d.from(0.0, 1.1), wind: d.from(0.0, 10.0), tilt: d.from(0.0, 1.57), slack: d.from(0.0, 0.15), rise: if whole && d.of(3) == 0 { d.from(-0.3, 0.3) } else { 0.0 }, corners, strips, holds };
            if design.trouble() == 0 { return design; }
        }
    }
    /// The design as the board has it, in mm and degrees; `self` in the same.
    fn numbers(&self) -> Vec<f32> {
        let mut v = vec![match self.copies { Copies::Pair => 0.0, Copies::One => 1.0, Copies::Around(n) => n as f32 }, self.motion as u32 as f32, self.fabric as f32, self.rate, self.stroke, self.wind, self.tilt, self.slack, self.rise, self.corners.len() as f32, self.strips.len() as f32, self.holds.len() as f32];
        v.extend(self.corners.iter().flatten()); for s in &self.strips { v.extend(s.ends.iter().flatten()); v.extend([s.wide, s.thick, s.wood as f32]); } for h in &self.holds { v.extend([h.at[0], h.at[1], h.r]); } v
    }
    /// The same for the page.
    pub fn write(&self) -> Vec<f32> {
        let mm = |v: f32| (v * 1e6).round() * 1e-3; let deg = |v: f32| (v.to_degrees() * 1e3).round() * 1e-3; let mut d = self.clone();
        (d.stroke, d.tilt, d.slack, d.rise) = (deg(d.stroke), deg(d.tilt), (d.slack * 1e4).round() * 1e-2, mm(d.rise)); for c in &mut d.corners { *c = c.map(mm); }
        for s in &mut d.strips { s.ends = s.ends.map(|e| e.map(mm)); (s.wide, s.thick) = (mm(s.wide), mm(s.thick)); } for h in &mut d.holds { h.at = h.at.map(mm); h.r = mm(h.r); } d.numbers()
    }
    /// Reads what the page wrote; nothing if it is cut short or not made of numbers.
    pub fn read(v: &[f32]) -> Option<Design> {
        if v.len() < 12 || v.iter().any(|x| !x.is_finite() || x.abs() > 1e5) { return None; }
        let count = |i: usize| v[i].clamp(0.0, 400.0) as usize; let (nc, ns, nh) = (count(9), count(10), count(11)); if v.len() < 12 + 3 * nc + 7 * ns + 3 * nh { return None; }
        let (corners, rest) = v[12..].split_at(3 * nc); let (strips, holds) = rest.split_at(7 * ns); let m = |x: f32| x * 1e-3;
        Some(Design {
            copies: match v[0] as u32 { 0 => Copies::Pair, 1 => Copies::One, n => Copies::Around(n.min(24)) }, motion: [Motion::Still, Motion::Flap, Motion::Turn, Motion::Blown][(v[1] as usize).min(3)], fabric: (v[2] as usize).min(3),
            rate: v[3].clamp(0.0, 5.0), stroke: v[4].clamp(0.0, 80.0).to_radians(), wind: v[5].clamp(0.0, 12.0), tilt: v[6].clamp(0.0, 90.0).to_radians(), slack: v[7].clamp(0.0, 25.0) * 1e-2, rise: m(v[8]),
            corners: corners.chunks(3).map(|c| [m(c[0]), m(c[1]), m(c[2])]).collect(),
            strips: strips.chunks(7).map(|s| Strip { ends: [[m(s[0]), m(s[1])], [m(s[2]), m(s[3])]], wide: m(s[4].clamp(1.0, 60.0)), thick: m(s[5].clamp(0.3, 30.0)), wood: (s[6] as usize).min(WOODS.len() - 1) }).collect(),
            holds: holds[..3 * nh].chunks(3).map(|h| Hold { at: [m(h[0]), m(h[1])], r: m(h[2].clamp(2.0, 500.0)) }).collect(),
        })
    }
    pub fn count(&self) -> usize { match self.copies { Copies::One => 1, Copies::Pair => 2, Copies::Around(n) => n.max(1) as usize } }
    /// Where a place on the board is on copy `k`.
    pub fn copy(&self, k: usize, p: [f32; 2]) -> [f32; 2] {
        match self.copies { Copies::Around(n) => { let (s, c) = (TAU * k as f32 / n as f32).sin_cos(); [p[0] * c - p[1] * s, p[0] * s + p[1] * c] } _ if k == 1 => [-p[0], p[1]], _ => p }
    }
    /// And back.
    pub fn uncopy(&self, k: usize, p: [f32; 2]) -> [f32; 2] { match self.copies { Copies::Around(n) => self.copy((n as usize - k) % n as usize, p), _ => self.copy(k, p) } }
    /// The outline as a ring of points, its bowed edges as arcs.
    pub fn ring(&self) -> Vec<[f32; 2]> {
        let n = self.corners.len(); let mut out: Vec<[f32; 2]> = vec![];
        for i in 0..n {
            let (a, b, bow) = (self.corners[i], self.corners[(i + 1) % n], self.corners[i][2]); let (p, q) = ([a[0], a[1]], [b[0], b[1]]); let long = far(p, q); if long < 1e-4 { continue; } out.push(p); if bow.abs() < 5e-4 { continue; }
            // a circle through both ends, as deep as the bow
            let deep = bow.clamp(-1.5 * long, 1.5 * long); let side = [-(q[1] - p[1]) / long, (q[0] - p[0]) / long]; let half = 2.0 * (2.0 * deep / long).atan(); let m = ((long * half / half.sin().abs().max(0.05) * half.signum() / 0.008).abs().ceil() as usize).clamp(4, 48);
            for k in 1..m { let t = k as f32 / m as f32; let turn = half * (2.0 * t - 1.0); let (along, up) = if half.abs() < 1e-3 { (t, 4.0 * t * (1.0 - t) * deep) } else { (0.5 + 0.5 * turn.sin() / half.sin(), 0.5 * long * (turn.cos() - half.cos()) / half.sin()) }; let c = mix(p, q, along); out.push([c[0] + side[0] * up, c[1] + side[1] * up]); }
        }
        out
    }
    pub fn area(&self) -> f32 { 0.5 * sides(&self.ring()).map(|(a, b)| cross(a, b)).sum::<f32>().abs() }
    /// How long the edge is around one piece.
    pub fn edge(&self) -> f32 { sides(&self.ring()).map(|(a, b)| far(a, b)).sum::<f32>().max(1e-6) }
    /// How far out anything gets from the middle.
    pub fn reach(&self) -> f32 { self.ring().into_iter().chain(self.strips.iter().flat_map(|s| s.ends)).chain(self.holds.iter().map(|h| h.at)).map(|p| p[0].hypot(p[1])).fold(0.05, f32::max) }
    /// Why it cannot be built, for the page to say; 0 if it can. 1: no piece of canvas; 2: the outline crosses itself; 3: two copies
    /// lie over each other; 4: larger than two meters to a side of the middle.
    pub fn trouble(&self) -> u32 {
        let ring = self.ring(); if self.corners.len() < 3 || self.area() < 4e-4 { return 1; } if self.reach() > 2.0 { return 4; }
        let e: Vec<_> = sides(&ring).collect(); if (0..e.len()).any(|i| (i + 2..e.len()).any(|j| (i > 0 || j + 1 < e.len()) && meet(e[i].0, e[i].1, e[j].0, e[j].1))) { return 2; }
        // copies are turned all alike, so the first tells for all
        for k in 1..self.count() { let other: Vec<[f32; 2]> = ring.iter().map(|p| self.copy(k, *p)).collect(); if e.iter().any(|a| sides(&other).any(|b| meet(a.0, a.1, b.0, b.1))) || ring.iter().any(|p| within(*p, &other)) { return 3; } }
        0
    }
    /// How far a batten or a clamp is from a place, and the way the batten runs.
    fn near(&self, p: [f32; 2]) -> impl Iterator<Item = (f32, Option<[f32; 2]>)> + '_ {
        self.strips.iter().map(move |s| { let d = sub(s.ends[1], s.ends[0]); let l = dot(d, d).sqrt().max(1e-6); let t = (dot(sub(p, s.ends[0]), d) / (l * l)).clamp(0.0, 1.0); (far(p, mix(s.ends[0], s.ends[1], t)), Some([d[0] / l, d[1] / l])) }).chain(self.holds.iter().map(move |h| ((far(p, h.at) - h.r).max(0.0), None)))
    }
    /// How the canvas at a place is cut fuller than drawn: across the battens beside it, never along them; and where it climbs, by as much
    /// longer as the way around is there. A symmetric matrix.
    pub fn fuller(&self) -> impl Fn([f32; 2]) -> [f32; 3] + '_ { let climb = self.seam().map_or(0.0, |s| self.rise * (1.0 - s.1 / PI) / (TAU - 2.0 * s.1)); move |p| {
        let mut t = [0.0f32; 3]; let mut all = 0.0; for (d, way) in self.near(p) { if let Some(w) = way { let k = 1.0 / (d * d + 1e-4).powi(2); all += k; t = [t[0] + k * w[0] * w[0], t[1] + k * w[0] * w[1], t[2] + k * w[1] * w[1]]; } }
        let k = 1.0 / all.max(1e-20); let r = p[0].hypot(p[1]).max(1e-3); let (c, s, more) = (p[0] / r, p[1] / r, (1.0 + (climb / r).powi(2)).sqrt() - 1.0);
        [1.0 + self.slack * (1.0 - t[0] * k) + more * s * s, -self.slack * t[1] * k - more * c * s, 1.0 + self.slack * (1.0 - t[2] * k) + more * c * c]
    } }
    /// Where the screw starts to climb: in the middle of the widest gap that the outline leaves around the middle, and half that gap.
    fn seam(&self) -> Option<(f32, f32)> {
        if self.rise == 0.0 || self.copies != Copies::One { return None; } let ring = self.ring(); if within([0.0; 2], &ring) { return None; }
        let mut a: Vec<f32> = ring.iter().filter(|p| p[0].hypot(p[1]) > 1e-3).map(|p| p[1].atan2(p[0])).collect(); a.sort_by(f32::total_cmp); let first = *a.first()?;
        a.windows(2).map(|w| (w[0], w[1] - w[0])).chain([(*a.last()?, first + TAU - *a.last()?)]).max_by(|a, b| a.1.total_cmp(&b.1)).map(|(from, gap)| (from + 0.5 * gap, 0.5 * gap))
    }
    /// How the board stands in the room.
    pub fn stands(&self) -> Quat { Quat::turn(V3::Y, -self.tilt) }
    /// How high its middle is, so that it swings clear of the floor.
    pub fn high(&self) -> f32 { let r = self.reach(); 0.06 + (r * self.tilt.sin()).max(if self.motion == Motion::Flap { 0.68 * r } else { 0.3 * r }).max(0.6 * self.rise.abs()) }
    /// From places on the board to where they start in the room, for copy `k`: the canvas bellies between the battens by as much as it is
    /// fuller, and climbs about the middle.
    pub fn place(&self) -> impl Fn(usize, [f32; 2], bool) -> V3 + '_ {
        let (seam, q, up) = (self.seam(), self.stands(), V3::Z * self.high()); let slope = (self.slack * (2.0 + self.slack)).sqrt() * if self.tilt > 0.25 * PI { 1.0 } else { -1.0 };
        move |k, p, canvas| {
            let climb = seam.map_or(0.0, |(s, gap)| self.rise * (((p[1].atan2(p[0]) - s).rem_euclid(TAU) - gap) / (TAU - 2.0 * gap) - 0.5) * (1.0 - gap / PI));
            let belly = if canvas { slope * self.near(p).map(|n| n.0).fold(f32::MAX, f32::min).min(0.5) } else { 0.0 };
            let p = self.copy(k, p); up + q.rot(v3(p[1], -p[0], climb + if self.strips.is_empty() && self.holds.is_empty() { 0.0 } else { belly }))
        }
    }
    /// The battens as parts for copy `k`, laid flat at the origin: each is clamped where a hold has it, by the hub that is part `hub`. One that
    /// goes on through a hold is one on each side of it. What a hold has all of moves with the hub: that comes second.
    pub fn battens(&self, k: usize, hub: usize) -> (Vec<Batten>, Vec<Strip>) {
        let (mut out, mut stiff) = (vec![], vec![]);
        for s in &self.strips {
            let long = far(s.ends[0], s.ends[1]); if long < 0.005 { continue; } let d = sub(s.ends[1], s.ends[0]).map(|v| v / long);
            let mut held: Vec<[f32; 2]> = self.holds.iter().filter_map(|h| { let to = sub(h.at, s.ends[0]); let (t, off) = (dot(to, d), cross(d, to)); let half = (h.r * h.r - off * off).max(0.0).sqrt(); let e = [(t - half).max(0.0), (t + half).min(long)]; (half > 0.0 && e[1] - e[0] > 0.002).then_some(e) }).collect();
            held.sort_by(|a, b| a[0].total_cmp(&b[0])); let mut some: Vec<[f32; 2]> = vec![]; for h in held { match some.last_mut() { Some(l) if h[0] < l[1] + 0.02 => l[1] = l[1].max(h[1]), _ => some.push(h) } }
            let at = |t: f32| { let p = self.copy(k, mix(s.ends[0], s.ends[1], t / long)); v3(p[0], p[1], 0.0) }; let (young, density) = WOODS[s.wood]; let mut piece = |from: f32, to: f32, clamp: [Option<(usize, f32)>; 2]| out.push(Batten { from: at(from), to: at(to), wide: s.wide, thick: s.thick, young, density, clamp });
            if some.is_empty() { piece(0.0, long, [None; 2]); continue; }
            for (i, h) in some.iter().enumerate() {
                let own = Some((hub, h[1] - h[0])); if i == 0 && h[0] >= 0.012 { piece(0.0, h[1], [None, own]); }
                match some.get(i + 1) { Some(n) => piece(h[0], n[1], [own, Some((hub, n[1] - n[0]))]), None if long - h[1] >= 0.012 => piece(h[0], long, [own, None]), None => {} }
                stiff.push(Strip { ends: [mix(s.ends[0], s.ends[1], h[0] / long), mix(s.ends[0], s.ends[1], h[1] / long)], ..*s });
            }
        }
        (out, stiff)
    }
    pub fn holds_at(&self, p: [f32; 2]) -> bool { self.holds.iter().any(|h| far(p, h.at) < h.r) }
    /// What is stiff of copy `k`, about the middle: its clamps, a mast where the canvas climbs, and what of the battens is held.
    pub fn hub(&self, k: usize, stiff: &[Strip], middle: V3) -> Mesh {
        let (q, place) = (self.stands(), self.place()); let mut m = Mesh::default();
        for h in &self.holds {
            let (climbs, r) = (self.seam().is_some() && h.at[0].hypot(h.at[1]) < 1e-3, h.r); let (r, t) = if climbs { (self.mast(), 0.5 * self.rise.abs() + 0.03) } else { (r, (0.35 * r).min(0.005)) }; let c = 0.4 * t.min(0.005);
            let at = if climbs { V3::ZERO } else { place(k, h.at, false) - middle }; m.add(&Mesh::lathe(&[[0.0, -t], [r - c, -t], [r, c - t], [r, t - c], [r - c, t], [0.0, t]], 40).moved(q, at));
        }
        for s in stiff { let e = s.ends.map(|p| place(k, p, false) - middle); let way = e[1] - e[0]; m.add(&Mesh::cuboid(v3(s.wide / 2.0, s.thick / 2.0, way.len() / 2.0)).moved(Quat::between(V3::Z, way).times(Quat::turn(V3::Z, turned(Quat::between(V3::Z, way), q.rot(V3::Z)))), (e[0] + e[1]) * 0.5)); }
        m
    }
    /// How thick the mast is that a climbing canvas goes around.
    fn mast(&self) -> f32 { (self.ring().iter().map(|p| p[0].hypot(p[1])).fold(f32::MAX, f32::min) - 0.003).clamp(0.003, 0.03) }
    /// The way copy `k` turns about when it flaps, so that a positive angle lifts it.
    pub fn hinge(&self, k: usize) -> V3 { let out = self.copy(k, [1.0, 0.0]); self.stands().rot(v3(out[1], -out[0], 0.0).cross(V3::Z)) }
    pub fn axis(&self) -> V3 { self.stands().rot(V3::Z) }
    /// How fast it beats or turns a step on: a motor takes a while to get there, the wind has its own way.
    pub fn speed(&self, set: &[f32; 6], t: f32, now: f32) -> f32 { match self.motion { Motion::Still => 0.0, Motion::Flap => set[0], Motion::Turn => set[0].min(MOTOR / TAU) * ease(t / 2.0), Motion::Blown => now } }
    /// Turns the hubs to where they are at a moment.
    pub fn drive(&self, r: &mut [Rigid], hubs: &[usize], t: f32, beat: f32, set: &[f32; 6]) {
        for (k, &i) in hubs.iter().enumerate() {
            r[i].q = match self.motion { Motion::Still => Quat::ID, Motion::Flap => Quat::turn(self.hinge(k), ease(t) * (stroke(set) * (TAU * beat).sin() + 0.08)), _ => Quat::turn(self.axis(), TAU * beat.fract()) };
        }
    }
}
/// How fast the motor can turn a hub, rad/s. Like a hand it is only so strong: the quicker the beat, the shorter the stroke.
const MOTOR: f32 = 10.0;
/// How far a hub really swings to each side.
pub fn stroke(set: &[f32; 6]) -> f32 { let (a, most) = (set[2] * PI / 180.0, MOTOR / (TAU * set[0]).max(1e-3)); a / (1.0 + (a / most).powi(4)).powf(0.25) }
/// How fast the wind turns it a frame later, turns a second: `twist` is how the air turns it, N m, and `lazy` how much it resists that.
/// Its bearing takes a little.
pub fn blown(now: f32, twist: f32, lazy: f32) -> f32 { ((now + twist / lazy / (60.0 * TAU)) * 0.998).clamp(-MOTOR / TAU, MOTOR / TAU) }
/// How far to turn something about Z before `q`, so that its own Y ends up as near to `to` as it can.
fn turned(q: Quat, to: V3) -> f32 { let l = q.conj().rot(to); (-l.x).atan2(l.y) }
/// Throws the same numbers every time, for trying designs that nobody thought of.
pub struct Dice(u64);
impl Dice {
    pub fn new(which: u64) -> Dice { let mut d = Dice((which + 1).wrapping_mul(0x9e37_79b9_7f4a_7c15)); for _ in 0..8 { d.next(); } d }
    fn next(&mut self) -> f32 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; (self.0 >> 40) as f32 / (1u64 << 24) as f32 }
    fn from(&mut self, a: f32, b: f32) -> f32 { a + (b - a) * self.next() }
    fn of(&mut self, n: usize) -> usize { ((self.next() * n as f32) as usize).min(n - 1) }
}
