//! Raptor FW 1.5.9, 50 Hz IR2 only. See orbbec-rle-frame.md §19.
//! Keep entropy in transmission order, not decoded pixels or guessed blank blocks.
const HEADER: usize = 328;
mod relock;
const BLOCKS: usize = 240 * 150;
// JPEG prediction spans rows. The live FIFO must stay below one full image;
// the offline horizontal-only trial is separately limited to one row.
const ROW: usize = 240;

type Result<T> = std::result::Result<T, &'static str>;

struct Table(Vec<u16>);
impl Table {
    fn new(dht: &[u8], dc: bool) -> Result<Self> {
        let mut table = vec![0; 65536];
        let mut symbols = dht[16..].iter();
        let mut base = 0;
        for (i, &count) in dht[..16].iter().enumerate() {
            for _ in 0..count {
                let size = i + 1;
                let end = base + (65536 >> size);
                let &v = symbols.next().ok_or("short Huffman table")?;
                // JPEG reserves the all-ones prefix for fill bits.
                if end >= 65536
                    || (dc && v > 11)
                    || (!dc && (v & 15 > 10 || (v & 15 == 0 && v != 0 && v != 0xf0)))
                {
                    return Err("invalid Huffman code");
                }
                table[base..end].fill(((size as u16) << 8) | v as u16);
                base = end;
            }
        }
        if symbols.next().is_some() {
            return Err("extra Huffman symbols");
        }
        Ok(Self(table))
    }

    #[inline]
    fn read(&self, bytes: &[u8], bit: &mut usize) -> Result<usize> {
        let b = &bytes[*bit / 8..];
        let word = u32::from_be_bytes([0, b[0], b[1], b[2]]);
        let code = self.0[((word >> (8 - (*bit & 7))) & 65535) as usize];
        if code == 0 {
            return Err("invalid Huffman prefix");
        }
        *bit += (code >> 8) as usize;
        Ok((code & 255) as usize)
    }
}

struct Format {
    header: Vec<u8>,
    dc: Table,
    ac: Table,
}
impl Format {
    fn new(h: &[u8]) -> Result<Self> {
        if h[..6] != [255, 216, 255, 224, 0, 16]
            || h[20..25] != [255, 219, 0, 67, 0]
            || h[89..102] != [255, 192, 0, 11, 8, 4, 176, 7, 128, 1, 1, 17, 0]
            || h[102..107] != [255, 196, 0, 31, 0]
            || h[135..140] != [255, 196, 0, 181, 16]
            || h[318..] != [255, 218, 0, 8, 1, 1, 0, 0, 63, 0]
        {
            return Err("unsupported IR2 JPEG layout");
        }
        Ok(Self {
            header: h.to_vec(),
            dc: Table::new(&h[107..135], true)?,
            ac: Table::new(&h[140..318], false)?,
        })
    }

    fn block(&self, bytes: &[u8], bit: &mut usize, end: usize) -> Result<()> {
        let amplitude = self.dc.read(bytes, bit)?;
        *bit += amplitude;
        let mut k = 1;
        while k < 64 {
            if *bit >= end {
                return Err("short JPEG block");
            }
            let ac = self.ac.read(bytes, bit)?;
            if ac == 0 {
                break;
            }
            k += 1 + (ac >> 4);
            *bit += ac & 15;
        }
        if k > 64 || *bit > end {
            return Err("invalid JPEG run or amplitude");
        }
        Ok(())
    }
}

// Entropy bits are MSB first. Keep three sentinel bytes for 16-bit lookahead;
// the reader checks every symbol against the true length, not these sentinels.
fn unstuff(scan: &[u8], bytes: &mut Vec<u8>) -> Result<usize> {
    bytes.clear();
    let mut it = scan.iter().copied();
    while let Some(b) = it.next() {
        if b == 255 {
            let mut marker = it.next();
            if marker != Some(0) {
                while marker == Some(255) {
                    marker = it.next();
                }
                if marker != Some(217) || it.any(|x| x != 0) {
                    return Err("invalid IR2 end marker or padding");
                }
                let end = bytes.len() * 8;
                bytes.extend_from_slice(&[255; 3]);
                return Ok(end);
            }
        }
        bytes.push(b);
    }
    Err("missing IR2 EOI")
}

#[derive(Default)]
struct Prefix {
    bytes: Vec<u8>,
    bits: usize,
    blocks: usize,
}
impl Prefix {
    fn save(&mut self, data: &[u8], start: usize, end: usize, blocks: usize) {
        self.blocks = blocks;
        self.bits = end - start;
        self.bytes.clear();
        let shift = start % 8;
        for pair in data[start / 8..].windows(2).take(self.bits.div_ceil(8)) {
            self.bytes
                .push((u16::from_be_bytes([pair[0], pair[1]]) >> (8 - shift)) as u8);
        }
    }

    fn join(&self, header: &[u8], body: &[u8], bits: usize, jpeg: &mut Vec<u8>) {
        jpeg.clear();
        jpeg.extend_from_slice(header);
        let mut emit = |b| {
            jpeg.push(b);
            if b == 255 {
                jpeg.push(0);
            }
        };
        for &b in &self.bytes[..self.bits / 8] {
            emit(b);
        }
        let shift = self.bits % 8;
        let mut high = if shift == 0 {
            0
        } else {
            self.bytes[self.bits / 8] & (255u8 << (8 - shift))
        };
        for &b in &body[..(shift + bits).div_ceil(8)] {
            emit(high | (b >> shift));
            high = ((b as u16) << (8 - shift)) as u8;
        }
        let pad = (8 - (shift + bits) % 8) % 8;
        if pad != 0 {
            // Apply one-fill before stuffing the last byte.
            if jpeg.ends_with(&[255, 0]) {
                jpeg.pop();
            }
            let last = jpeg.last_mut().unwrap();
            *last |= (1 << pad) - 1;
            if *last == 255 {
                jpeg.push(0);
            }
        }
        jpeg.extend_from_slice(&[255, 217]);
    }
}

#[derive(Default)]
pub struct Decoder {
    recovery: relock::Recovery,
    format: Option<Format>,
    previous: Option<u32>,
    prefix: Prefix,
    entropy: Vec<u8>,
    jpeg: Vec<u8>,
}
impl Decoder {
    /// Full reset for a new session or JPEG format.
    pub fn reset(&mut self) {
        self.recovery = Default::default();
        self.discontinuity();
    }

    /// Drop buffered bits after transport loss, keeping the restart anchor for relock.
    pub fn discontinuity(&mut self) {
        self.recovery.lost(self.prefix.blocks);
        self.previous = None;
        self.prefix = Prefix::default();
    }

    pub(crate) fn confirming(&self) -> bool {
        self.recovery.confirming
    }

    #[cfg(test)]
    fn prepare(&mut self, raw: &[u8], pts: u32) -> Result<bool> {
        self.prepare_bounded(raw, pts, 1)
    }

    fn prepare_bounded(&mut self, raw: &[u8], pts: u32, limit: usize) -> Result<bool> {
        let h = raw.get(..HEADER).ok_or("short IR2 header")?;
        if self
            .previous
            .is_some_and(|p| !(15000..=25000).contains(&pts.wrapping_sub(p)))
        {
            self.discontinuity();
        }
        if self.format.as_ref().is_none_or(|f| f.header != h) {
            self.reset();
            self.format = Some(Format::new(h)?);
        }
        let format = self.format.as_ref().unwrap();
        let end = unstuff(&raw[HEADER..], &mut self.entropy)?;
        let mut bit = 0;
        let old = self.prefix.blocks;
        for _ in 0..BLOCKS - old {
            format.block(&self.entropy, &mut bit, end)?;
        }
        let cut = bit;
        for _ in 0..old {
            format.block(&self.entropy, &mut bit, end)?;
        }
        let padding =
            |p: usize| end - p < 8 && (p..end).all(|i| self.entropy[i / 8] & (128 >> (i % 8)) != 0);
        let mut next = old;
        while !padding(bit) {
            if next - old >= limit || next + 1 >= BLOCKS {
                return Err("unexpected IR2 block surplus");
            }
            format.block(&self.entropy, &mut bit, end)?;
            next += 1;
        }
        if self.recovery.active() {
            let boundary = self.recovery.locate(format, &self.entropy, end, next - old)?;
            if !self.recovery.confirming || boundary != (next, cut) {
                self.recovery.seed(&mut self.prefix, &self.entropy, bit, boundary);
                self.previous = Some(pts);
                return Err(relock::HOLD);
            }
        }
        let delta = if next == 0 { 0 } else { format.delta(&self.entropy, cut)? };
        self.recovery.observe(next, delta, h[25]);
        if next != 0 {
            self.prefix.join(h, &self.entropy, cut, &mut self.jpeg);
            self.prefix.save(&self.entropy, cut, bit, next);
        }
        self.previous = Some(pts);
        Ok(next != 0)
    }

    /// Offline hypothesis only. Discard the first clean frame after a reset and
    /// seed a separate decoder from its real trailing blocks, never stale bits.
    /// `phase` is the candidate offset at the beginning of that frame.
    pub fn trial_from_tail(
        raw: &[u8],
        pts: u32,
        phase: usize,
    ) -> std::result::Result<Self, String> {
        let mut candidate = Self::default();
        candidate.decode(raw, pts)?;
        let count = phase.saturating_add(candidate.pending_blocks());
        if count >= ROW {
            return Err("trial exceeds IR2 block row".into());
        }
        if phase != 0 {
            let format = candidate.format.as_ref().ok_or("missing IR2 format")?;
            let end = (candidate.entropy.len() - 3) * 8;
            let mut bit = 0;
            for _ in 0..BLOCKS - phase {
                format.block(&candidate.entropy, &mut bit, end)?;
            }
            let cut = bit;
            for _ in 0..count {
                format.block(&candidate.entropy, &mut bit, end)?;
            }
            candidate.prefix.save(&candidate.entropy, cut, bit, count);
        }
        Ok(candidate)
    }

    /// Complete blocks reserved for the following image, not a pixel correction.
    pub fn pending_blocks(&self) -> usize {
        self.prefix.blocks
    }

    /// One ordered IR2 image, before filtering or pairing. `pts` is the UVC clock.
    pub fn decode(&mut self, raw: &[u8], pts: u32) -> std::result::Result<Vec<u8>, String> {
        self.decode_at(raw, pts, 1)
    }

    /// One clock domain per decoder: direct PTS or low 32 bits of monotonic µs.
    pub(crate) fn decode_at(
        &mut self,
        raw: &[u8],
        tick: u32,
        limit: usize,
    ) -> std::result::Result<Vec<u8>, String> {
        let result = self
            .prepare_bounded(raw, tick, limit)
            .map_err(str::to_owned)
            .and_then(|changed| {
                crate::rle::decode_mjpg_gray(if changed { &self.jpeg } else { raw }, 1920, 1200)
            });
        if let Err(error) = &result && error != relock::HOLD {
            self.discontinuity();
        }
        result
    }
}

#[cfg(test)]
mod tests;
