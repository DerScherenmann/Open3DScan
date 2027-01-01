//! Reacquire the IR2 image boundary after a transport discontinuity. A clock
//! gap invalidates every buffered bit, not necessarily the encoder's phase.
use super::{BLOCKS, Format, Prefix, ROW, Result};

pub(super) const HOLD: &str = "IR2 resync: waiting for consecutive boundary confirmation";

impl Format {
    // Only called at starts of complete blocks validated by Format::block.
    pub(super) fn delta(&self, bytes: &[u8], mut bit: usize) -> Result<i32> {
        let n = self.dc.read(bytes, &mut bit)?;
        if n == 0 {
            return Ok(0);
        }
        let mut v = 0;
        for i in bit..bit + n {
            v = 2 * v + i32::from((bytes[i / 8] >> (7 - i % 8)) & 1);
        }
        Ok(if v < 1 << (n - 1) {
            v + 1 - (1 << n)
        } else {
            v
        })
    }
}

#[derive(Default)]
pub(super) struct Recovery {
    // The last observed predictor restart, not a constant fitted to a target.
    anchor: Option<i32>,
    prior: Option<usize>,
    pub(super) confirming: bool,
}

impl Recovery {
    pub(super) fn observe(&mut self, phase: usize, delta: i32, quant: u8) {
        // DC * quant / 8 is the mean level relative to neutral grey. Near
        // neutral, ordinary differences can imitate a restart too easily.
        self.anchor = (phase > 0 && delta.abs() * i32::from(quant) >= 8 * 32).then_some(delta);
        self.prior = None;
        self.confirming = false;
    }

    pub(super) fn lost(&mut self, phase: usize) {
        if self.anchor.is_some() && self.prior.is_none() && phase != 0 {
            self.prior = Some(phase);
        }
        self.confirming = false;
    }

    pub(super) fn active(&self) -> bool {
        self.prior.is_some()
    }

    // Rewalk only on recovery. Match the first DC and the candidate tail
    // without using the previous count to choose among competing edges.
    pub(super) fn locate(
        &self,
        f: &Format,
        data: &[u8],
        end: usize,
        extra: usize,
    ) -> Result<(usize, usize)> {
        let anchor = self.anchor.ok_or("unknown IR2 restart")?;
        let prior = self.prior.ok_or("unknown IR2 phase")?;
        // Two missed containers may each carry two additional blocks.
        let upper = (prior + 4).min(BLOCKS - 1);
        let close = |d: i32| (d - anchor).abs() <= (anchor.abs() / 12).max(3);
        let aligned = close(f.delta(data, 0)?);
        let mut found = None;
        let mut bit = 0;
        for i in 0..BLOCKS + extra {
            if i >= BLOCKS - ROW.max(upper) && close(f.delta(data, bit)?) {
                if found.is_some() {
                    return Err("ambiguous IR2 restart");
                }
                found = Some((BLOCKS + extra - i, bit));
            }
            f.block(data, &mut bit, end)?;
        }
        match found {
            None if aligned && extra == 0 => Ok((0, bit)),
            Some((n, cut)) if n == extra && aligned => Ok((n, cut)),
            Some((n, cut))
                if n < BLOCKS && !aligned && n >= prior + extra && n <= upper + extra =>
            {
                Ok((n, cut))
            }
            _ => Err("unconfirmed IR2 restart"),
        }
    }

    pub(super) fn seed(
        &mut self,
        prefix: &mut Prefix,
        data: &[u8],
        bit: usize,
        boundary: (usize, usize),
    ) {
        let (count, cut) = boundary;
        prefix.save(data, cut, bit, count);
        // The confirmation frame starts after this newly validated tail,
        // including any surplus observed in the seed itself.
        self.prior = Some(count);
        self.confirming = true;
    }
}
