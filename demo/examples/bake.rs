//! Measures the demo's boot and spring once and keeps the results for the page: demo/*.bin.
use softcore::fine::{Fine, Measured, P3};
use softcore::{Mesh, V3};
fn measure(name: &str, mesh: &Mesh, size: f64, young: f64, nu: f64, density: f64, pieces: usize, held: impl Fn(P3) -> u8) {
    let t = std::time::Instant::now();
    let mut normals = vec![];
    Mesh::normals(&mesh.verts, &mesh.tris, &mut normals);
    let p = |v: &V3| [v.x as f64, v.y as f64, v.z as f64];
    let skin: Vec<(P3, P3)> = mesh.verts.iter().zip(&normals).map(|(v, n)| (p(v), p(n))).collect();
    let m: Measured = Fine::new(mesh, size, young, nu, density, held).measure(pieces, &skin);
    println!("{name}: {} cubes, {} rounds, {:.1} s; {} slices, {} vertices, {} KB", m.cubes, m.rounds, t.elapsed().as_secs_f64(), m.mid.len(), m.verts.len(), m.save().len() / 1024);
    std::fs::write(format!("demo/{name}.bin"), m.save()).expect("run it from the repository");
}
fn main() {
    let which = std::env::args().nth(1).unwrap_or_default();
    if which != "spring" {
        let mesh = softcore_demo::boot_mesh();
        let top = mesh.bounds().1.z as f64 - 4e-3;
        measure("boot", &mesh, 0.7e-3, 1.5e6, 0.45, 1100.0, 36, |p| if p[2] < 4e-3 { 1 } else if p[2] > top { 2 } else { 0 });
    }
    if which != "boot" {
        let (mesh, pin) = softcore_demo::spring_mesh();
        println!("a pin pulls {:.3} mm from the spring's middle", pin * 1e3);
        let (wire, top) = (0.8e-3f64, pin as f64 + 0.4e-3);
        let near = |p: P3, z: f64| p[0].powi(2) + p[1].powi(2) + (p[2] - z).powi(2) < (1.3 * wire).powi(2);
        measure("spring", &mesh, 0.2e-3, 200e9, 0.3, 7850.0, 40, |p| if near(p, -top) { 1 } else if near(p, top) { 2 } else { 0 });
    }
}
