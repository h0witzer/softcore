//! Softcore: real-time soft bodies for assemblies.
//!
//! A part is modeled straight, at rest. Softcore reads its mesh, builds a light simulation rig
//! from it and moves the same mesh with that rig; the part's geometry is never changed. Three
//! rigs share one solver:
//!
//! * a **rod** for hoses and cables ([`World::add_rod`]): stretch, bending and twist;
//! * a **cloth** for thin sheets ([`World::add_cloth`]): stretch, bending and air;
//! * a **lattice** for rubber ([`World::add_rubber`]): the mesh sits in a cage of small
//!   tetrahedra, so any closed mesh works, thin ribs included.
//!
//! The assembly's parts are [`Rigid`]s: driven by joints (infinite mass) or free. The method is
//! XPBD in small steps (Macklin et al. 2016, 2019), with Cosserat rods (Kugelstadt and Schömer
//! 2016) and the stable neo-Hookean tetrahedron (Macklin and Müller 2021). Materials take real
//! units (metres, kilograms, seconds, pascals). It is made to look and act plausibly at viewport
//! rates, not to give stresses.
#![forbid(unsafe_code)]
pub mod math;
pub mod mesh;
mod solve;
pub use math::{v3, Quat, V3};
pub use mesh::Mesh;
pub use solve::{Rigid, Rod, Skin, Tether, World};

/// Rubber: Young's modulus (Pa), Poisson's ratio, density (kg/m³).
#[derive(Clone, Copy, Debug)]
pub struct Rubber { pub young: f32, pub poisson: f32, pub density: f32 }
/// Hose or cable: bending stiffness EI and twist stiffness GJ (N·m²), mass a metre, radius (m).
#[derive(Clone, Copy, Debug)]
pub struct Hose { pub bend: f32, pub twist: f32, pub mass_per_m: f32, pub radius: f32 }
/// Cloth: mass a m², stretch and bend spring rates (N/m).
#[derive(Clone, Copy, Debug)]
pub struct Cloth { pub mass_per_m2: f32, pub stretch: f32, pub bend: f32 }
