//! Opt-in offline precision replay from a paired, recorded Raw + Derived source.
//! Run with `cargo run --release -p scan-backend --features experimental-t14
//! --example reconstruct_precision -- RAW DERIVED OUTPUT fixed VOXEL_MM` (or `adaptive MIN_MM MAX_MM MAX_SAMPLES`).
#[cfg(feature = "experimental-t14")]
fn main() -> Result<(), Box<dyn std::error::Error>> {
    use scan_api::resolution::{AdaptiveRange, ResolutionMode};
    use scan_backend::ops::derived_fusion::{
        fuse_from_derived, fuse_spatial_from_derived, raw_reference_for,
    };
    use std::{
        io::{BufWriter, Write},
        path::PathBuf,
        time::Instant,
    };

    let args: Vec<_> = std::env::args_os().skip(1).collect();
    if !(args.len() == 5 && args[3] == "fixed" || args.len() == 7 && args[3] == "adaptive") {
        return Err("usage: reconstruct_precision RAW DERIVED OUTPUT.obj {fixed VOXEL_MM | adaptive MIN_MM MAX_MM MAX_SAMPLES}".into());
    }
    let (raw, derived, output) = (
        PathBuf::from(&args[0]),
        PathBuf::from(&args[1]),
        PathBuf::from(&args[2]),
    );
    let mm = |i: usize| -> Result<f32, Box<dyn std::error::Error>> {
        let n: f32 = args[i]
            .to_str()
            .ok_or("resolution must be UTF-8")?
            .parse()?;
        if !n.is_finite() {
            return Err("resolution must be finite".into());
        }
        Ok(n)
    };
    if output.exists() {
        return Err("refusing to overwrite an existing artifact".into());
    }
    let t = Instant::now();
    let input = raw_reference_for(&raw)?;
    let mesh = if args[3] == "fixed" {
        let result =
            fuse_from_derived(&derived, ResolutionMode::Fixed { voxel_mm: mm(4)? }, &input)?;
        println!("method=fixed stats={:?}", result.stats);
        result.volume.extract_mesh(0.0)
    } else {
        let budget: usize = args[6]
            .to_str()
            .ok_or("sample budget must be UTF-8")?
            .parse()?;
        let result = fuse_spatial_from_derived(
            &derived,
            AdaptiveRange {
                min_mm: mm(4)?,
                max_mm: mm(5)?,
            },
            &input,
            budget,
        )?;
        let topology = result.volume.topology();
        println!(
            "method=adaptive frames={} points={} coarse_mm={} fine_mm={} coarse_leaves={} fine_leaves={} canonical_samples={}",
            result.frames,
            result.points,
            result.coarse_mm,
            result.fine_mm,
            topology.coarse_leaves,
            topology.fine_leaves,
            topology.sample_keys().count()
        );
        result.volume.extract(1)
    };
    if mesh.indices.is_empty() {
        return Err("no supported surface was extracted".into());
    }
    let mut writer = BufWriter::new(
        std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&output)?,
    );
    writeln!(
        writer,
        "# experimental TSDF; coordinates in mm; Raw bytes={} CRC32={:08x}",
        input.size_bytes, input.crc32
    )?;
    for [x, y, z] in &mesh.vertices {
        writeln!(writer, "v {x} {y} {z}")?;
    }
    for [a, b, c] in &mesh.indices {
        writeln!(writer, "f {} {} {}", a + 1, b + 1, c + 1)?;
    }
    writer.flush()?;
    println!(
        "vertices={} triangles={} seconds={:.3}",
        mesh.vertices.len(),
        mesh.indices.len(),
        t.elapsed().as_secs_f64()
    );
    Ok(())
}

#[cfg(not(feature = "experimental-t14"))]
fn main() {
    eprintln!("reconstruct_precision requires --features experimental-t14");
    std::process::exit(2);
}
