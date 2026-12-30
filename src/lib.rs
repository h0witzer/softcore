//! Softcore: real-time soft bodies for assemblies.
//!
//! A part is modeled straight, at rest. Softcore reads its mesh, builds a light simulation rig
//! from it and moves the same mesh with that rig; the part's geometry is never changed. Four
//! rigs share one world:
//!
//! * a **rod** for hoses and cables ([`World::add_rod`]): stretch, bending and twist;
//! * a **cloth** for thin sheets and the battens sewn to them ([`World::add_cloth`]). It moves on the
//!   graphics card, with the Neural Deformable Optimizer (the crate `softcore-gpu`);
//! * a **lattice** for rubber ([`World::add_rubber`]): the mesh sits in a cage of small
//!   tetrahedra. For chunky parts: a wall thinner than a cell comes out too stiff;
//! * a **chain** for long parts of any shape, thin folded walls included ([`World::add_chain`]):
//!   the straight part is measured once in fine detail ([`fine`]), then a few dozen frames carry
//!   its true stiffness, its walls follow, and walls that face each other cannot pass through.
//!
//! The assembly's parts are [`Rigid`]s: driven by joints (infinite mass) or free. The method of the
//! other three is XPBD in small steps (Macklin et al. 2016, 2019), with Cosserat rods (Kugelstadt and Schömer
//! 2016) and the stable neo-Hookean tetrahedron (Macklin and Müller 2021). Materials take real
//! units (metres, kilograms, seconds, pascals). It is made to look and act plausibly at viewport
//! rates, not to give stresses.
#![forbid(unsafe_code)]
mod chain;
pub mod cloth;
mod cut;
pub mod fine;
pub mod math;
pub mod mesh;
pub mod part;
mod shape;
mod solve;
pub use math::{v3, Quat, V3};
pub use mesh::Mesh;
pub use shape::Solid;
pub use chain::Chain;
pub use cloth::{Batten, Cloth, Fabric};
pub use solve::{Grip, Rigid, Rod, Skin, Tether, World};

/// Rubber: Young's modulus (Pa), Poisson's ratio, density (kg/m³).
#[derive(Clone, Copy, Debug)]
pub struct Rubber { pub young: f32, pub poisson: f32, pub density: f32 }
/// Hose or cable: bending stiffness EI and twist stiffness GJ (N·m²), mass a metre, radius (m).
#[derive(Clone, Copy, Debug)]
pub struct Hose { pub bend: f32, pub twist: f32, pub mass_per_m: f32, pub radius: f32 }
