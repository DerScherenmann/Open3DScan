//! Offline only. Detect repeated IR1 wire spans, never repair or admit a frame.
#[path = "inspect_ir1/fragments.rs"]
mod fragments;
const BLOCK: usize = 12276;
use scan_io::raw_recording::{RawReader, StreamKind};
use std::{
    collections::BTreeMap,
    fs::File,
    io::{self, BufReader},
};
#[path = "../src/capture_integrity/rle_tokens.rs"]
mod rle;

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

// Distinguish exact expansion from row continuity. Not a padding or image validator.
fn expansion(b: &[u8]) -> (bool, bool) {
    let row = rle::RLE_ROW_STRIDE_1920;
    let mut total = 0;
    let mut crossing = false;
    let exact = rle::walk(b, row * 1200, |_, _, n| {
        total += n;
        crossing |= total % row < n && total % row != 0;
    })
    .is_ok();
    (exact, crossing)
}
fn main() -> io::Result<()> {
    let mut args = std::env::args_os().skip(1);
    let path = args.next().expect("path to .raptor-raw");
    let output = match (args.next(), args.next(), args.next()) {
        (None, None, None) => None,
        (Some(flag), Some(dir), None) if flag == "--fragments" => {
            Some(std::path::PathBuf::from(dir))
        }
        _ => {
            return Err(io::Error::other(
                "expected FILE [--fragments NEW_DIRECTORY]",
            ));
        }
    };
    let mut src = RawReader::open(BufReader::new(File::open(path)?))?;
    if let Some(dir) = &output {
        std::fs::create_dir(dir)?;
    }
    let mut exported = (0, 0);
    let mut counts = BTreeMap::new();
    let mut offsets = BTreeMap::new();
    let mut sealed = false;
    let mut trials = 0;
    let mut recovered = 0;
    while let Some(r) = src.next_record()? {
        if r.kind == StreamKind::RecordingEnd {
            sealed = true;
        }
        if r.kind != StreamKind::Ir1
            || r.fourcc.to_le_bytes() != *b"MJPG"
            || (r.width, r.height) != (1920, 1200)
            || r.payload.starts_with(&[255, 216, 255])
        {
            continue;
        }
        let b = &r.payload;
        let (exact, crossing) = expansion(b);
        let hits = spans(b);
        if !exact && let Some(dir) = &output {
            let rows = fragments::export(dir, r.sequence, b, &hits)?;
            exported.0 += usize::from(rows > 0);
            exported.1 += rows;
        }
        *counts
            .entry((exact, crossing, !hits.is_empty()))
            .or_insert(0usize) += 1;
        let mut tested = false;
        for (start, lag, len) in hits {
            *offsets.entry(start % BLOCK).or_insert(0usize) += 1;
            // Falsification only: would removing ONE entire identical copy restore all row boundaries?
            if !exact && len >= lag {
                tested = true;
                let mut trial = b.clone();
                trial.drain(start..start + lag);
                if expansion(&trial) == (true, false) {
                    recovered += 1;
                    break;
                }
            }
        }
        trials += usize::from(tested);
    }
    if counts.is_empty() {
        return Err(io::Error::other("no matching IR1 records"));
    }
    println!("sealed={sealed} frames (exact, cross-row token, repeated span): {counts:?}");
    if output.is_some() {
        println!(
            "Diagnostic fragments: {} frames, {} rows; absolute Y unverified; no frames repaired",
            exported.0, exported.1
        );
    }
    println!(
        "one-copy deletion control: {recovered}/{trials} exact without row crossings (not accepted)"
    );
    let mut ranked: Vec<_> = offsets.into_iter().collect();
    ranked.sort_by_key(|r| std::cmp::Reverse(r.1));
    ranked.truncate(6);
    println!("top span starts modulo {BLOCK} (offset,count): {ranked:?}");
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn exact_repeat_not_padding_or_near_match() {
        let mut wire = vec![0; 3 * BLOCK + 4];
        assert!(spans(&wire).is_empty());
        let start = 5108;
        for i in 0..1024 {
            wire[start + i] = (i * i / 53) as u8;
        }
        wire[start - 1] = 1;
        wire[start + 1024] = 1;
        wire.copy_within(start..start + 1024, start + BLOCK);
        assert_eq!(spans(&wire), vec![(start, BLOCK, 1024)]);
        wire[start + BLOCK + 512] ^= 1;
        assert!(spans(&wire).iter().all(|x| x.2 < 1024));
    }
}
