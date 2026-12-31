//! Offline ideal face pairs and open slots, not sensor accuracy data.
use scan_slam::{FusionWeighting, TsdfVolume};

fn main() {
    println!("shape,width,phase,band,interior_faces,crossing_faces,max_z_error");
    for shape in ["slab", "slot"] {
        for width in [0.5, 0.75, 1., 1.25, 1.5, 2., 2.5] {
            for phase in [0.017, 0.097, 0.177] {
                for band in [2., 3., 4.] {
                    let mut volume = TsdfVolume::new(0.25);
                    for sign in [-1., 1.] {
                        if shape == "slot" && sign < 0. {
                            continue;
                        }
                        let z = phase
                            + if shape == "slab" {
                                sign * width / 2.
                            } else {
                                0.
                            };
                        let mut points = Vec::new();
                        for ix in -40..=40 {
                            let x = ix as f64 * 0.1;
                            if shape == "slot" && x.abs() < width / 2. {
                                continue;
                            }
                            for iy in -40..=40 {
                                points.push([x + phase, iy as f64 * 0.1, z]);
                            }
                        }
                        let rays = vec![[0., 0., sign]; points.len()];
                        volume
                            .integrate_frame_reported(
                                &points,
                                &rays,
                                None,
                                Some(&rays),
                                None,
                                band,
                                &FusionWeighting::UNIFORM,
                                None,
                            )
                            .unwrap();
                    }
                    let m = volume.extract_mesh_filtered(1., 1, 0);
                    let mut faces = 0;
                    let mut crossing = 0;
                    let mut error = 0.0_f64;
                    for f in m.indices {
                        let p = f.map(|i| m.vertices[i as usize].map(f64::from));
                        if p.iter()
                            .any(|q| (q[0] - phase).abs() > 2.5 || q[1].abs() > 2.5)
                        {
                            continue;
                        }
                        faces += 1;
                        let axis = if shape == "slab" { 2 } else { 0 };
                        if p.iter().any(|q| q[axis] < phase) && p.iter().any(|q| q[axis] >= phase) {
                            crossing += 1;
                        }
                        for q in p {
                            let target = if shape == "slab" { width / 2. } else { 0. };
                            error = error.max(((q[2] - phase).abs() - target).abs());
                        }
                    }
                    println!("{shape},{width},{phase},{band},{faces},{crossing},{error}");
                }
            }
        }
    }
}
