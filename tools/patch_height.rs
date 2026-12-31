//! Offline diagnostic pipe: fixed-height values or `?`, then local triangle indices.
use scan_slam::credibility::patch_heights;
use std::io::{self, Read};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut input = String::new();
    io::stdin().take(32 << 20).read_to_string(&mut input)?;
    let mut tokens = input.split_whitespace();
    let mut next = || tokens.next().ok_or("short patch");
    let n: usize = next()?.parse()?;
    let m: usize = next()?.parse()?;
    if n > 200_000 || m > 500_000 {
        return Err("oversized patch".into());
    }
    let mut z = Vec::new();
    for _ in 0..n {
        z.push(match next()? {
            "?" => None,
            value => Some(value.parse()?),
        });
    }
    let mut faces = Vec::new();
    for _ in 0..m {
        faces.push([next()?.parse()?, next()?.parse()?, next()?.parse()?]);
    }
    if tokens.next().is_some() {
        return Err("unexpected input".into());
    }
    for value in patch_heights(&z, &faces)? {
        println!("{value}");
    }
    Ok(())
}
