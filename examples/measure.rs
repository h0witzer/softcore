//! Measures a bar, a coil and a boot from their meshes alone and compares them with paper.
use softcore::fine::*;
use softcore::*;
use std::time::Instant;

/// A tube of radius `r` along a line of points, capped.
pub fn tube(path: &[[f64; 3]], r: f64, sides: usize) -> Mesh {
    let v = |p: [f64; 3]| v3(p[0] as f32, p[1] as f32, p[2] as f32);
    let mut m = Mesh::default();
    let mut u = V3::X;
    for i in 0..path.len() {
        let t = (v(path[(i + 1).min(path.len() - 1)]) - v(path[i.max(1) - 1])).unit();
        u = (u - t * u.dot(t)).unit();
        let w = t.cross(u);
        for k in 0..sides { let (s, c) = (std::f32::consts::TAU * k as f32 / sides as f32).sin_cos(); m.verts.push(v(path[i]) + (u * c + w * s) * r as f32); }
    }
    let n = sides as u32;
    for i in 0..path.len() as u32 - 1 { for k in 0..n { let (a, b) = (i * n + k, i * n + (k + 1) % n); m.tris.extend([[a, b, b + n], [a, b + n, a + n]]); } }
    for (base, flip) in [(0, true), ((path.len() as u32 - 1) * n, false)] { for k in 1..n - 1 { let t = [base, base + k, base + k + 1]; m.tris.push(if flip { [t[0], t[2], t[1]] } else { t }); } }
    m
}
fn run(name: &str, mesh: &Mesh, young: f64, nu: f64, ends: (f64, f64), pieces: usize) -> Measured {
    let t = Instant::now();
    let e = Fine::size_for(mesh, std::env::args().nth(2).and_then(|a| a.parse().ok()).unwrap_or(60000.0));
    let fine = Fine::new(mesh, e, young, nu, 1100.0, |p| if p[2] < ends.0 { 1 } else if p[2] > ends.1 { 2 } else { 0 });
    let t1 = t.elapsed().as_secs_f64();
    let m = fine.measure(pieces, &[]);
    println!("{name}: cubes of {:.2} mm, {} of them, {} corners; filled {t1:.2} s, measured {:.2} s in {} rounds; {} frames, path {:.1} mm", e * 1e3, m.cubes, fine.nodes.len(), t.elapsed().as_secs_f64() - t1, m.rounds, m.mid.len(), m.path * 1e3);
    m
}
/// The far end's stiffness, held from turning, by putting the joints one after another.
fn whole(m: &Measured) -> [[f64; 6]; 6] {
    let end = m.mid[m.mid.len() - 1];
    let mut give = [[0.0; 6]; 6];
    for (at, k) in m.joint.iter().zip(&m.stiff) {
        let arm = [end[0] - at[0], end[1] - at[1], end[2] - at[2]];
        let cr = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        for l in 0..6 {
            let mut f = [0.0; 6]; f[l] = 1.0;
            if l < 3 { let t = cr(arm, [f[0], f[1], f[2]]); f[3] = t[0]; f[4] = t[1]; f[5] = t[2]; }
            let x = solve(k, f);
            let t = cr([x[3], x[4], x[5]], arm);
            for a in 0..6 { give[a][l] += x[a] + if a < 3 { t[a] } else { 0.0 }; }
        }
    }
    let mut k = [[0.0; 6]; 6];
    for l in 0..6 { let mut e = [0.0; 6]; e[l] = 1.0; let v = solve(&give, e); for a in 0..6 { k[a][l] = v[a]; } }
    k
}
fn solve(a: &[[f64; 6]; 6], b: [f64; 6]) -> [f64; 6] {
    let (mut a, mut b) = (*a, b);
    for i in 0..6 {
        let p = (i..6).max_by(|x, y| a[*x][i].abs().total_cmp(&a[*y][i].abs())).unwrap_or(i);
        a.swap(i, p); b.swap(i, p);
        for r in i + 1..6 { let f = a[r][i] / a[i][i]; for c in i..6 { a[r][c] -= f * a[i][c]; } b[r] -= f * b[i]; }
    }
    for i in (0..6).rev() { for c in i + 1..6 { b[i] -= a[i][c] * b[c]; } b[i] /= a[i][i]; }
    b
}
fn main() {
    use std::f64::consts::{PI, TAU};
    let which = std::env::args().nth(1).unwrap_or("bar".into());
    match which.as_str() {
        "bar" => {
            let (r, l, e) = (3e-3, 40e-3, 1e6);
            let m = run("bar", &tube(&(0..=40).map(|i| [0.0, 0.0, l * i as f64 / 40.0]).collect::<Vec<_>>(), r, 48), e, 0.45, (1e-3, l - 1e-3), 24);
            let k = whole(&m);
            let (area, i, l) = (PI * r * r, PI * r.powi(4) / 4.0, l - 2e-3);
            println!("  stretch {:.1} N/m, paper {:.1}; sideways {:.2} N/m, paper {:.2}; twist {:.3e}, paper {:.3e}", k[2][2], e * area / l, k[0][0], 12.0 * e * i / l.powi(3) / (1.0 + 12.0 * e * i / (0.9 * e / 2.9 * area * l * l)), k[5][5], e / 2.9 * 2.0 * i / l);
        }
        "coil" => {
            let (d, big, n, p, e) = (2e-3, 11e-3, 5.0, 4e-3, 200e9);
            let q: Vec<_> = (0..=240).map(|i| { let a = TAU * n * i as f64 / 240.0; [big / 2.0 * a.cos(), big / 2.0 * a.sin(), p * a / TAU] }).collect();
            let m = run("coil", &tube(&q, d / 2.0, 24), e, 0.3, (-0.4e-3, n * p + 0.4e-3), 60);
            println!("  stretch {:.0} N/m, spring formula {:.0}", whole(&m)[2][2], e / 2.6 * d.powi(4) / (8.0 * big.powi(3) * n));
        }
        "lamp" => {
            let (d, r, n, e) = (0.8e-3f64, 6e-3f64, 60usize, 200e9);
            let (mesh, pin) = Mesh::spring(d as f32, r as f32, 1.1e-3, n, 8);
            let t = Instant::now();
            let pin = pin as f64 + d / 2.0;
            let near = |p: [f64; 3], z: f64| p[0].powi(2) + p[1].powi(2) + (p[2] - z).powi(2) < (1.3 * d).powi(2);
            let size = std::env::args().nth(2).and_then(|a| a.parse().ok()).unwrap_or(0.2) * 1e-3;
            let fine = Fine::new(&mesh, size, e, 0.3, 7850.0, |p| if near(p, -pin) { 1 } else if near(p, pin) { 2 } else { 0 });
            for pieces in [40, 80, 240] {
                let m = fine.measure(pieces, &[]);
                // ends free to turn: a pull along the line of the pins, and what moves with it
                println!("lamp: {} cubes of {:.2} mm, {} rounds, {} frames, path {:.0} mm, {:.1} s; {:.2} g", m.cubes, size * 1e3, m.rounds, m.mid.len(), m.path * 1e3, t.elapsed().as_secs_f64(), m.mass.iter().sum::<f64>() * 1e3);
                for (i, k) in m.stiff.iter().enumerate() { if (0..6).any(|a| !(k[a][a] > 0.0 && k[a][a] < 1e14)) { println!("  joint {i} of {}: {:?}, frame masses {:.2e} {:.2e}", m.stiff.len(), (0..6).map(|a| k[a][a]).collect::<Vec<_>>(), m.mass[i], m.mass[i + 1]); } }
                println!("  stretch {:.1} N/m, spring formula {:.1} (the turns alone)", whole(&m)[2][2], e / 2.6 * d.powi(4) / (8.0 * (2.0 * r).powi(3) * n as f64));
            }
        }
        _ => {
            let m = run("boot", &Mesh::bellows(10.5e-3, 1.6e-3, 2.5e-3, 8, 1.4e-3, 5e-3, 72), 2.5e6, 0.45, (4e-3, 57.2e-3), 36);
            let k = whole(&m);
            println!("  stretch {:.1} N/m, sideways {:.1} N/m, bend {:.4} N·m, twist {:.4} N·m", k[2][2], k[0][0], k[3][3], k[5][5]);
            let bad = m.stiff.iter().filter(|k| (0..6).any(|i| !(k[i][i] > 0.0) || k[i][i] > 1e12)).count();
            println!("  joints that came out wrong: {bad}; bend stiffness of each: {:?}", m.stiff.iter().map(|k| (k[3][3] * 1e3).round() / 1e3).collect::<Vec<_>>());
        }
    }
}
