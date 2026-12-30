//! Vectors and quaternions in f32.
use std::ops::{Add, AddAssign, Mul, Neg, Sub, SubAssign};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct V3 { pub x: f32, pub y: f32, pub z: f32 }
#[inline] pub const fn v3(x: f32, y: f32, z: f32) -> V3 { V3 { x, y, z } }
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
    #[inline] pub fn blend(self, o: Quat, t: f32) -> Quat {
        let s = if self.v.dot(o.v) + self.w * o.w < 0.0 { -t } else { t };
        Quat { v: self.v * (1.0 - t), w: self.w * (1.0 - t) }.plus(o, s).unit()
    }
}

/// A quaternion written out, for turning many vectors.
#[derive(Clone, Copy)]
pub struct Turn([V3; 3]);
impl Turn {
    #[inline] pub fn of(q: Quat) -> Turn { Turn([q.rot(V3::X), q.rot(V3::Y), q.rot(V3::Z)]) }
    #[inline] pub fn rot(&self, p: V3) -> V3 { self.0[0] * p.x + self.0[1] * p.y + self.0[2] * p.z }
}
