//! Softcore's solver on the graphics card: the Neural Deformable Optimizer (NeDO) of Zhou, Zhou, Cao,
//! Macklin and Chen, 2026. Cloth, battens and rubber are one kind of thing here: points with mass and
//! an energy. Each short step of time is a search for the lowest energy, and a very small network
//! (113,574 numbers) that sees only a point and its neighbors says where every point should go next.
//! Whatever it says, no two layers may pass: between every two pieces that could meet lies a plane that
//! neither may cross.
//!
//! The method, the network's shape and the energies follow the authors' own code,
//! <https://github.com/zhojyu/nedo> (Apache-2.0); see NOTICE. The shader is `nedo.wgsl`, and keeps to
//! what every WebGPU device must offer, so that it runs in a browser too.
//!
//! In here y is up, because that is what the network learned. [`up`] and [`down`] turn to and from z up.
mod build;
mod card;
mod parts;
#[cfg(feature = "wgpu")]
mod play;
pub use build::{curve, pose, Laid};
pub use card::{Card, Job, Write, BUFFERS, FIXED, STEPS};
pub use parts::Part;
#[cfg(feature = "wgpu")]
pub use play::*;

/// The network: NeDO's own, trained on for thin cloth, battens and rubber. For non-commercial use only
/// (gpu/net/README.md).
pub const NET: &[u8] = include_bytes!("../net/cloth.net");

pub type P = [f32; 3];
pub const NONE: u32 = u32::MAX;
/// From z up to y up, and back.
pub fn up(p: P) -> P { [p[0], p[2], -p[1]] }
pub fn down(p: P) -> P { [p[0], -p[2], p[1]] }

/// A triangle of cloth: its rest shape (the inverse of its two edges in its own plane, by columns), area (m²),
/// shear and area stiffness (N/m), its two sets of threads as directions over the two edges, and their pull (N/m).
#[derive(Clone, Copy, Debug)]
pub struct Tri { pub at: [u32; 3], pub rest: [f32; 4], pub area: f32, pub shear: f32, pub bulk: f32, pub warp: [f32; 2], pub weft: [f32; 2], pub pull: [f32; 2] }
/// Two triangles that share an edge: the two far corners, then the edge; energy half `stiff` times the angle squared.
#[derive(Clone, Copy, Debug)]
pub struct Hinge { pub at: [u32; 4], pub stiff: f32 }
/// One link of a batten and the point after it ([`NONE`] at the end): its length and the next one's, bending stiffness EI (N m²), stretch stiffness (N/m).
#[derive(Clone, Copy, Debug)]
pub struct Link { pub at: [u32; 3], pub long: [f32; 2], pub bend: f32, pub pull: f32 }
/// A stitch: a place between some points that is held at a place between some others. The weights of the first add up to 1, of
/// the others to -1.
#[derive(Clone, Copy, Debug)]
pub struct Sewn { pub at: [u32; 7], pub weight: [f32; 7], pub stiff: f32 }
/// A tetrahedron of rubber: the inverse of its three edges, by columns, volume, and the two moduli (Pa).
#[derive(Clone, Copy, Debug)]
pub struct Tet { pub at: [u32; 4], pub rest: [P; 3], pub volume: f32, pub mu: f32, pub lambda: f32 }

/// Everything soft, at rest or wherever it starts.
#[derive(Clone, Debug, Default)]
pub struct Scene {
    pub x: Vec<P>, pub mass: Vec<f32>, pub rub: Vec<f32>,
    pub tris: Vec<Tri>, pub hinges: Vec<Hinge>, pub links: Vec<Link>, pub sewn: Vec<Sewn>, pub tets: Vec<Tet>,
    /// Which points feel each other in the network: the edges of the mesh, and those of battens.
    pub joined: Vec<[u32; 2]>,
    /// The skin that must not pass through itself.
    pub faces: Vec<[u32; 3]>,
    /// Points held by a part: which point, which part, where on it.
    pub held: Vec<(u32, u32, P)>,
    pub parts: Vec<Part>,
}

#[derive(Clone, Copy, Debug)]
pub struct Settings {
    /// Steps a second, and passes of the network in each.
    pub rate: f32, pub passes: u32,
    /// Gravity, m/s².
    pub down: P,
    /// How much of its speed a thing keeps for a second.
    pub keep: f32,
    /// How much a sheet resists bending faster, as the time, s, over which that is as much as its stiffness; 0 for none.
    pub loss: f32,
    /// Contact: how near is touching (m), how stiff (N/m), how far to look (m).
    pub near: f32, pub stiff: f32, pub reach: f32,
    pub layers: bool,
    /// The air: how it moves (m/s), and half its weight times the drag of a flat sheet (kg/m³); 0 for none.
    pub wind: P, pub air: f32,
    /// The most steps in one call.
    pub most: u32,
}
impl Default for Settings { fn default() -> Self { Settings { rate: 720.0, passes: 6, down: [0.0, -9.81, 0.0], keep: 1.0, loss: 0.0, near: 0.002, stiff: 1000.0, reach: 0.003, layers: true, wind: [0.0; 3], air: 0.75, most: 50 } } }
