//! Measures the demo's boot once and keeps the result for the page: demo/boot.bin.
use softcore::fine::{Fine, P3};
use softcore::{Mesh, V3};
fn main() {
    let t = std::time::Instant::now();
    let mesh = softcore_demo::boot_mesh();
    let (_, hi) = mesh.bounds();
    let mut normals = vec![];
    Mesh::normals(&mesh.verts, &mesh.tris, &mut normals);
    let p = |v: &V3| [v.x as f64, v.y as f64, v.z as f64];
    let skin: Vec<(P3, P3)> = mesh.verts.iter().zip(&normals).map(|(v, n)| (p(v), p(n))).collect();
    let top = hi.z as f64 - 4e-3;
    let m = Fine::new(&mesh, 0.7e-3, 1.5e6, 0.45, 1100.0, |p| if p[2] < 4e-3 { 1 } else if p[2] > top { 2 } else { 0 }).measure(36, &skin);
    println!("{} cubes, {} rounds, {:.1} s; {} vertices, {} KB", m.cubes, m.rounds, t.elapsed().as_secs_f64(), m.verts.len(), m.save().len() / 1024);
    std::fs::write("demo/boot.bin", m.save()).expect("run it from the repository");
}
