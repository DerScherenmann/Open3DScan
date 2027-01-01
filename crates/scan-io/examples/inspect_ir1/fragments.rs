//! Offline IR1 fragments. No replacement images, no admission to stereo.
use std::{
    io::{self, Write},
    path::Path,
};

const WIDTH: usize = 1920;
const ROW: usize = 3360;
const HEIGHT: usize = 1200;

// Independent, bounded token parser in logical byte order. No token may
// straddle the requested boundary. A run of zeros alone is not a row ID.
fn expand(src: &[u8], mut pos: usize, out: &mut [u8]) -> Option<usize> {
    let mut used = 0;
    while used < out.len() {
        let c = *src.get(pos)?;
        pos += 1;
        let n = usize::from(c & 127);
        if n == 0 {
            return None;
        }
        let dst = out.get_mut(used..used + n)?;
        if c >= 128 {
            dst.fill(*src.get(pos)?);
            pos += 1;
        } else {
            dst.copy_from_slice(src.get(pos..pos + n)?);
            pos += n;
        }
        used += n;
    }
    Some(pos)
}

fn edges(wire: &[u8], hits: &[(usize, usize, usize)]) -> [Vec<u8>; 2] {
    let none = || [Vec::new(), Vec::new()];
    if !wire.len().is_multiple_of(2) || wire.len() > 4_608_000 {
        return none();
    }
    let mut src = wire.to_vec();
    for pair in src.chunks_exact_mut(2) {
        pair.swap(0, 1);
    }
    let marker = [255, 0].repeat(7);
    let mut rows = Vec::new();
    let mut start = Some(0);
    let mut row = [0; ROW];
    for (mid, _) in src
        .windows(marker.len())
        .enumerate()
        .filter(|(_, w)| *w == marker)
    {
        if rows.len() >= 2 * HEIGHT {
            return none();
        }
        let end = expand(&src, mid, &mut row[WIDTH..]);
        let valid = start.zip(end).is_some_and(|(lo, hi)| {
            lo < mid && expand(&src, lo, &mut row[..WIDTH]) == Some(mid)
                && row[WIDTH..2880].iter().all(|&b| b == 0)
                // Quarantine both occurrences, including the intervening span.
                && !hits.iter().any(|&(from, lag, n)| {
                    lo < ((from + lag + n + 1) & !1) && hi > (from & !1)
                })
        });
        rows.push(valid.then_some(start).flatten());
        start = end;
    }
    let first = rows.iter().take_while(|r| r.is_some()).count();
    let last = rows.iter().rev().take_while(|r| r.is_some()).count();
    if first + last >= HEIGHT || first + last >= rows.len() {
        return none();
    }
    // A cut inside the packed low plane can still expand exactly: the
    // next row is then the first broken one. Do not export either neighbor.
    let first = first.saturating_sub(1);
    let last = last.saturating_sub(1);
    let anchored =
        start.is_some_and(|end| src.len() - end < 12280 && src[end..].iter().all(|&v| v == 0));
    let mut result = none();
    for (dst, group) in result
        .iter_mut()
        .zip([&rows[..first], &rows[rows.len() - last..]])
    {
        for &lo in group.iter().flatten() {
            if expand(&src, lo, &mut row).is_none() {
                return none();
            }
            for x in 0..WIDTH {
                let low = (row[2880 + x / 4] >> (6 - 2 * (x % 4))) & 3;
                dst.extend_from_slice(&(4 * u16::from(row[x]) + u16::from(low)).to_be_bytes());
            }
        }
    }
    if !anchored {
        result[1].clear();
    }
    result
}

pub(super) fn export(
    dir: &Path,
    seq: u32,
    wire: &[u8],
    hits: &[(usize, usize, usize)],
) -> io::Result<usize> {
    let mut total = 0;
    for (label, data) in ["prefix", "suffix"].into_iter().zip(edges(wire, hits)) {
        if data.is_empty() {
            continue;
        }
        let height = data.len() / (WIDTH * 2);
        let mut f = std::fs::File::create_new(dir.join(format!("ir1-{seq}-{label}.pgm")))?;
        writeln!(
            f,
            "P5\n# IR1 {seq} {label}: diagnostic fragment, absolute Y unverified\n{WIDTH} {height}\n1023"
        )?;
        f.write_all(&data)?;
        total += height;
    }
    Ok(total)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    #[ignore = "requires SCAN_IR1_FRAGMENT_RAW with intact Raptor IR1 frames"]
    fn compare_to_intact_pixels() {
        compare_samples(1);
        compare_samples(97);
    }
    fn compare_samples(step: u32) {
        use scan_io::raw_recording::{RawReader, StreamKind};
        let file = std::fs::File::open(std::env::var_os("SCAN_IR1_FRAGMENT_RAW").unwrap()).unwrap();
        let mut reader = RawReader::open(std::io::BufReader::new(file)).unwrap();
        let mut frames = 0;
        let mut totals = [0; 3];
        while let Some(record) = reader.next_record().unwrap() {
            if record.kind != StreamKind::Ir1
                || !record.sequence.is_multiple_of(step)
                || record.payload.len() < 500_000
                || (record.width, record.height) != (1920, 1200)
            {
                continue;
            }
            let wire = record.payload;
            let mut reference = Vec::new();
            if super::super::rle::walk(&wire, ROW * HEIGHT, |i, v, n| {
                if let Some(b) = v {
                    reference.resize(reference.len() + n, b);
                } else {
                    reference.extend((i..i + n).map(|p| wire[p ^ 1]));
                }
            })
            .is_err()
            {
                continue;
            }
            let block = super::super::BLOCK;
            let at = (wire.len() * (frames % 8 + 1) / 10 / block) * block + 5108;
            for (mode, count) in totals.iter_mut().enumerate() {
                let mut b = wire.clone();
                match mode {
                    0 => {
                        b.drain(at..at + block);
                    }
                    1 => b.copy_within(at..at + block, at + block),
                    _ => b.copy_within(at..at + 1024, at + 2 * block),
                }
                let [a, z] = edges(&b, &super::super::spans(&b));
                for (bytes, start) in [(&a, 0), (&z, HEIGHT - z.len() / (2 * WIDTH))] {
                    for (i, pair) in bytes.chunks_exact(2).enumerate() {
                        let x = i % WIDTH;
                        let base = (start + i / WIDTH) * ROW;
                        let low = (reference[base + 2880 + x / 4] >> (6 - 2 * (x % 4))) & 3;
                        let actual = u16::from_be_bytes([pair[0], pair[1]]);
                        assert_eq!(
                            actual,
                            4 * u16::from(reference[base + x]) + u16::from(low),
                            "frame {frames} mode {mode} row {}",
                            base / ROW
                        );
                    }
                    *count += bytes.len() / (2 * WIDTH);
                }
            }
            frames += 1;
            if frames == 24 {
                break;
            }
        }
        eprintln!("{frames} originals; matching rows {totals:?}");
        assert_eq!(frames, 24);
        assert!(totals.iter().all(|&n| n > 24 * 900));
    }
    fn frame() -> Vec<u8> {
        let mut b = Vec::new();
        for y in 0..1200 {
            for (mut n, v) in [(1920, (y % 240 + 1) as u8), (960, 0), (480, 0x1b)] {
                while n > 0 {
                    let k = n.min(127);
                    b.extend([128 + k as u8, v]);
                    n -= k;
                }
            }
        }
        b.extend([0; 4]);
        for p in b.chunks_exact_mut(2) {
            p.swap(0, 1);
        }
        b
    }
    #[test]
    fn middle_damage_keeps_only_contiguous_edges_and_low_bits() {
        let mut b = frame();
        let stride = (b.len() - 4) / 1200;
        b[600 * stride + 1] = 0;
        let [top, bottom] = edges(&b, &[]);
        assert_eq!(top.len(), 599 * 3840);
        assert_eq!(bottom.len(), 598 * 3840);
        assert_eq!(&top[..8], &[0, 4, 0, 5, 0, 6, 0, 7]);
        assert_eq!(&bottom[..2], &((602u16 % 240 + 1) * 4).to_be_bytes());
        b.push(0);
        assert!(edges(&b, &[]).iter().all(Vec::is_empty));
    }
    #[test]
    fn unlocated_whole_row_loss_cannot_be_positioned() {
        let mut b = frame();
        let stride = (b.len() - 4) / 1200;
        b.drain(100 * stride..101 * stride);
        assert!(edges(&b, &[]).iter().all(Vec::is_empty));
    }
    #[test]
    fn dirty_tail_disables_bottom_anchor() {
        let mut b = frame();
        let stride = (b.len() - 4) / 1200;
        b[600 * stride + 1] = 0;
        *b.last_mut().unwrap() = 4;
        assert!(edges(&b, &[])[1].is_empty());
    }
}
