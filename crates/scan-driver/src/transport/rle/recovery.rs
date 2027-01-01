//! Experimental Raptor Blue7 row recovery, only after strict decoding failed.
//! Keep the separate PGM inspector as an offline pixel oracle.
use std::ops::Range;

pub struct PartialIr1 {
    pub gray: Vec<u8>,
    pub low: Vec<u8>,
    /// Half-open invalid sensor rows. Zero storage is not a measurement.
    pub gap: Range<usize>,
}

const BLOCK: usize = 12276;
// Same seeds as the live diagnostic; extend each match byte for byte.
fn spans(b: &[u8]) -> Vec<(usize, usize, usize)> {
    let mut hits = Vec::new();
    for lag in [BLOCK, 2 * BLOCK] {
        let mut end = 0;
        for i in (0..b.len().saturating_sub(lag + 255)).step_by(64) {
            if i < end {
                continue;
            }
            let a = &b[i..i + 256];
            if a != &b[i + lag..i + lag + 256]
                || a.windows(2).filter(|w| w[0] != w[1]).count() < 128
                || [1, 2, 4, 8, 16, 32, 64, 128]
                    .iter()
                    .any(|&p| a[p..] == a[..256 - p])
            {
                continue;
            }
            let mut start = i;
            while start > 0 && b[start - 1] == b[start + lag - 1] {
                start -= 1;
            }
            end = i + 256;
            while end + lag < b.len() && b[end] == b[end + lag] {
                end += 1;
            }
            hits.push((start, lag, end - start));
        }
    }
    hits
}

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

pub fn recover_ir1(wire: &[u8]) -> Option<PartialIr1> {
    if wire.len() % BLOCK != 4 || wire.len() > 4_608_000 || wire.len() < 32_000 {
        return None;
    }
    let hits = spans(wire);
    if hits.len() > 64 {
        return None;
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
            return None;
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
        return None;
    }
    // A cut inside the packed low plane can still expand exactly: the
    // next row is then the first broken one. Do not export either neighbor.
    let first = first.saturating_sub(1);
    let last = last.saturating_sub(1);
    let anchored =
        start.is_some_and(|end| src.len() - end < 12280 && src[end..].iter().all(|&v| v == 0));
    // Require two independent anchors and a majority of measured rows.
    if !anchored || first == 0 || last == 0 || first + last <= HEIGHT / 2 {
        return None;
    }
    let gap = first..HEIGHT - last;
    let mut gray = vec![0; WIDTH * HEIGHT];
    let mut low = vec![0; WIDTH * HEIGHT / 4];
    for (y, offset) in (0..first)
        .chain(gap.end..HEIGHT)
        .zip(rows[..first].iter().chain(&rows[rows.len() - last..]))
    {
        expand(&src, (*offset)?, &mut row)?;
        gray[y * WIDTH..(y + 1) * WIDTH].copy_from_slice(&row[..WIDTH]);
        low[y * 480..(y + 1) * 480].copy_from_slice(&row[2880..]);
    }
    Some(PartialIr1 { gray, low, gap })
}
