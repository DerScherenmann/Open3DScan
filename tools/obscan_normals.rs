//! Compare mesh normals in a bounded little-endian XYZ/indices/normal stream.
use scan_slam::tsdf::equal_face_normals;
use std::io::{self, Read};

fn triple(r: &mut impl Read) -> io::Result<[u32; 3]> {
    let mut b = [0; 12];
    r.read_exact(&mut b)?;
    Ok(std::array::from_fn(|i| {
        u32::from_le_bytes(b[4 * i..4 * i + 4].try_into().unwrap())
    }))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut r = io::stdin().lock();
    let [magic, nv, nf] = triple(&mut r)?;
    if magic != 0x4e524d31 || !(1..=16_000_000).contains(&nv) || !(1..=32_000_000).contains(&nf) {
        return Err("invalid diagnostic header".into());
    }
    let vertices = (0..nv)
        .map(|_| triple(&mut r).map(|p| p.map(f32::from_bits)))
        .collect::<io::Result<Vec<_>>>()?;
    let faces = (0..nf)
        .map(|_| triple(&mut r))
        .collect::<io::Result<Vec<_>>>()?;
    let normals = match std::env::args().skip(1).collect::<Vec<_>>().as_slice() {
        [] => equal_face_normals(&vertices, &faces)?,
        [arg] if arg == "--area" => scan_slam::tsdf::area_face_normals(&vertices, &faces)?,
        _ => return Err("expected optional --area".into()),
    };
    let (mut exact, mut close, mut zero) = (0usize, 0usize, 0usize);
    let mut worst = 0f64;
    for n in normals {
        let reference = triple(&mut r)?.map(f32::from_bits);
        if !reference.iter().all(|v| v.is_finite()) {
            return Err("invalid reference".into());
        }
        let delta = scan_slam::math::sub(n.map(f64::from), reference.map(f64::from));
        let error = scan_slam::math::norm(delta);
        exact += usize::from(n.map(f32::to_bits) == reference.map(f32::to_bits));
        close += usize::from(error <= 1e-6);
        zero += usize::from(n == [0.; 3]);
        worst = worst.max(error);
    }
    if r.read(&mut [0])? != 0 {
        return Err("trailing bytes".into());
    }
    println!("{nv} {nf} {exact} {close} {zero} {worst}");
    Ok(())
}
