//! Binary pipe for tools/obscan_credibility.py, little endian, XYZ in mm.
use scan_slam::credibility::{clip, diffuse};
use std::io::{self, BufReader, BufWriter, Read, Write};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let level: f32 = args.next().ok_or("missing level")?.parse()?;
    let passes: u8 = args.next().ok_or("missing passes")?.parse()?;
    let mut input = BufReader::new(io::stdin().lock());
    let mut word = || -> io::Result<u32> {
        let mut b = [0; 4];
        input.read_exact(&mut b)?;
        Ok(u32::from_le_bytes(b))
    };
    let (n, m) = (word()?, word()?);
    if n > 10_000_000 || m > 20_000_000 {
        return Err("oversized probe".into());
    }
    let mut points = Vec::with_capacity(n as usize);
    let mut scores = Vec::with_capacity(n as usize);
    let mut faces = Vec::with_capacity(m as usize);
    for _ in 0..n {
        points.push([word()?, word()?, word()?].map(f32::from_bits));
        scores.push(f32::from_bits(word()?));
    }
    for _ in 0..m {
        faces.push([word()?, word()?, word()?]);
    }
    let mesh = clip(&points, &faces, &diffuse(&scores, &faces, passes)?, level)?;
    let mut out = BufWriter::new(io::stdout().lock());
    out.write_all(&u32::try_from(mesh.vertices.len())?.to_le_bytes())?;
    for x in mesh.vertices.iter().flatten() {
        out.write_all(&x.to_le_bytes())?;
    }
    let counts = scan_slam::credibility::face_counts(&mesh.faces);
    for (face, count) in mesh.faces.iter().zip(counts) {
        for i in face {
            out.write_all(&i.to_le_bytes())?;
        }
        out.write_all(&u32::try_from(count)?.to_le_bytes())?;
    }
    out.flush()?;
    Ok(())
}
