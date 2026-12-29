//! Vectors and quaternions in f32.
use std::ops::{Add, AddAssign, Mul, Neg, Sub, SubAssign};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct V3 { pub x: f32, pub y: f32, pub z: f32 }
pub const fn v3(x: f32, y: f32, z: f32) -> V3 { V3 { x, y, z } }
impl V3 {
    pub const ZERO: V3 = v3(0.0, 0.0, 0.0);
    pub const X: V3 = v3(1.0, 0.0, 0.0);
    pub const Y: V3 = v3(0.0, 1.0, 0.0);
    pub const Z: V3 = v3(0.0, 0.0, 1.0);
    #[inline] pub fn dot(self, o: V3) -> f32 { self.x * o.x + self.y * o.y + self.z * o.z }
    #[inline] pub fn cross(self, o: V3) -> V3 { v3(self.y * o.z - self.z * o.y, self.z * o.x - self.x * o.z, self.x * o.y - self.y * o.x) }
    #[inline] pub fn len2(self) -> f32 { self.dot(self) }
    #[inline] pub fn len(self) -> f32 { self.len2().sqrt() }
    #[inline] pub fn unit(self) -> V3 { let l = self.len(); if l > 1e-12 { self * (1.0 / l) } else { V3::ZERO } }
    #[inline] pub fn lerp(self, o: V3, t: f32) -> V3 { self + (o - self) * t }
    #[inline] pub fn scale(self, o: V3) -> V3 { v3(self.x * o.x, self.y * o.y, self.z * o.z) }
    /// The lesser, and the greater, of each coordinate.
    #[inline] pub fn low(self, o: V3) -> V3 { v3(self.x.min(o.x), self.y.min(o.y), self.z.min(o.z)) }
    #[inline] pub fn high(self, o: V3) -> V3 { v3(self.x.max(o.x), self.y.max(o.y), self.z.max(o.z)) }
}
impl Add for V3 { type Output = V3; #[inline] fn add(self, o: V3) -> V3 { v3(self.x + o.x, self.y + o.y, self.z + o.z) } }
impl Sub for V3 { type Output = V3; #[inline] fn sub(self, o: V3) -> V3 { v3(self.x - o.x, self.y - o.y, self.z - o.z) } }
impl Mul<f32> for V3 { type Output = V3; #[inline] fn mul(self, s: f32) -> V3 { v3(self.x * s, self.y * s, self.z * s) } }
impl Neg for V3 { type Output = V3; #[inline] fn neg(self) -> V3 { v3(-self.x, -self.y, -self.z) } }
impl AddAssign for V3 { #[inline] fn add_assign(&mut self, o: V3) { *self = *self + o } }
impl SubAssign for V3 { #[inline] fn sub_assign(&mut self, o: V3) { *self = *self - o } }

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat { pub v: V3, pub w: f32 }
impl Quat {
    pub const ID: Quat = Quat { v: V3::ZERO, w: 1.0 };
    pub fn turn(axis: V3, angle: f32) -> Quat { let (s, c) = (angle * 0.5).sin_cos(); Quat { v: axis.unit() * s, w: c } }
    /// The shortest turn that takes direction `a` to `b`.
    pub fn between(a: V3, b: V3) -> Quat {
        let (a, b) = (a.unit(), b.unit());
        let d = a.dot(b);
        if d < -0.99999 {
            let side = if a.x.abs() < 0.9 { V3::X } else { V3::Y };
            return Quat::turn(a.cross(side), std::f32::consts::PI);
        }
        Quat { v: a.cross(b), w: 1.0 + d }.unit()
    }
    #[inline] pub fn conj(self) -> Quat { Quat { v: -self.v, w: self.w } }
    #[inline] pub fn times(self, o: Quat) -> Quat { Quat { v: o.v * self.w + self.v * o.w + self.v.cross(o.v), w: self.w * o.w - self.v.dot(o.v) } }
    #[inline] pub fn plus(self, o: Quat, s: f32) -> Quat { Quat { v: self.v + o.v * s, w: self.w + o.w * s } }
    #[inline] pub fn unit(self) -> Quat { let l = 1.0 / (self.v.len2() + self.w * self.w).sqrt().max(1e-12); Quat { v: self.v * l, w: self.w * l } }
    #[inline] pub fn rot(self, p: V3) -> V3 { let t = self.v.cross(p) * 2.0; p + t * self.w + self.v.cross(t) }
    pub fn blend(self, o: Quat, t: f32) -> Quat {
        let s = if self.v.dot(o.v) + self.w * o.w < 0.0 { -t } else { t };
        Quat { v: self.v * (1.0 - t), w: self.w * (1.0 - t) }.plus(o, s).unit()
    }
}

/// A quaternion written out, for turning many vectors.
#[derive(Clone, Copy)]
pub struct Turn([V3; 3]);
impl Turn {
    pub fn of(q: Quat) -> Turn { Turn([q.rot(V3::X), q.rot(V3::Y), q.rot(V3::Z)]) }
    #[inline] pub fn rot(&self, p: V3) -> V3 { self.0[0] * p.x + self.0[1] * p.y + self.0[2] * p.z }
}

/// Four numbers at once.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C, align(16))]
pub struct F4(pub [f32; 4]);
impl F4 {
    pub const ZERO: F4 = F4([0.0; 4]);
    #[inline(always)] pub fn all(a: f32) -> F4 { F4([a; 4]) }
    #[inline(always)] pub fn with(self, o: F4, f: impl Fn(f32, f32) -> f32) -> F4 { let (a, b) = (self.0, o.0); F4([f(a[0], b[0]), f(a[1], b[1]), f(a[2], b[2]), f(a[3], b[3])]) }
    #[inline(always)] pub fn sqrt(self) -> F4 { F4(self.0.map(f32::sqrt)) }
    #[inline(always)] pub fn most(self, o: F4) -> F4 { self.with(o, |a, b| if a > b { a } else { b }) }
    #[inline(always)] pub fn least(self, o: F4) -> F4 { self.with(o, |a, b| if a < b { a } else { b }) }
    /// 1 where it is below 0, else 0.
    #[inline(always)] pub fn below(self) -> F4 { F4(self.0.map(|a| if a < 0.0 { 1.0 } else { 0.0 })) }
    #[inline(always)] pub fn top(self) -> f32 { let a = self.0; let (b, c) = (if a[0] > a[1] { a[0] } else { a[1] }, if a[2] > a[3] { a[2] } else { a[3] }); if b > c { b } else { c } }
}
impl Add for F4 { type Output = F4; #[inline(always)] fn add(self, o: F4) -> F4 { self.with(o, |a, b| a + b) } }
impl Sub for F4 { type Output = F4; #[inline(always)] fn sub(self, o: F4) -> F4 { self.with(o, |a, b| a - b) } }
impl Mul for F4 { type Output = F4; #[inline(always)] fn mul(self, o: F4) -> F4 { self.with(o, |a, b| a * b) } }
impl std::ops::Div for F4 { type Output = F4; #[inline(always)] fn div(self, o: F4) -> F4 { self.with(o, |a, b| a / b) } }

/// Four vectors at once.
#[derive(Clone, Copy, Debug, Default)]
pub struct V4 { pub x: F4, pub y: F4, pub z: F4 }
impl V4 {
    pub const ZERO: V4 = V4 { x: F4::ZERO, y: F4::ZERO, z: F4::ZERO };
    #[inline(always)] pub fn get(p: &[V3], i: &[u32; 4]) -> V4 { let [a, b, c, d] = i.map(|i| p[i as usize]); V4 { x: F4([a.x, b.x, c.x, d.x]), y: F4([a.y, b.y, c.y, d.y]), z: F4([a.z, b.z, c.z, d.z]) } }
    #[inline(always)] pub fn all(p: V3) -> V4 { V4 { x: F4::all(p.x), y: F4::all(p.y), z: F4::all(p.z) } }
    #[inline(always)] pub fn lane(self, l: usize) -> V3 { v3(self.x.0[l], self.y.0[l], self.z.0[l]) }
    /// Adds each to its own point.
    #[inline(always)] pub fn add_to(self, p: &mut [V3], i: &[u32; 4]) { for k in 0..4 { p[i[k] as usize] += v3(self.x.0[k], self.y.0[k], self.z.0[k]); } }
    #[inline(always)] pub fn dot(self, o: V4) -> F4 { self.x * o.x + self.y * o.y + self.z * o.z }
}
impl Add for V4 { type Output = V4; #[inline(always)] fn add(self, o: V4) -> V4 { V4 { x: self.x + o.x, y: self.y + o.y, z: self.z + o.z } } }
impl Sub for V4 { type Output = V4; #[inline(always)] fn sub(self, o: V4) -> V4 { V4 { x: self.x - o.x, y: self.y - o.y, z: self.z - o.z } } }
impl Mul<F4> for V4 { type Output = V4; #[inline(always)] fn mul(self, s: F4) -> V4 { V4 { x: self.x * s, y: self.y * s, z: self.z * s } } }
