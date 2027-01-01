//! Offline only: rectified, fixed-depth virtual target. Not a real calibration.
use scan_driver::transport::raptor_bulk::ir2::Decoder;

// Six independent target bands: five fiducials and a narrower projected stripe.
// Compare the bright run against the current IR1 observation, not a stored image.
#[derive(Clone, Copy)]
struct Target([Option<i32>; 6]);

impl Target {
    fn read(gray: &[u8]) -> Self {
        Self(std::array::from_fn(|i| {
            let start = (96 + i * 192) * 1920;
            let row = &gray[start..start + 1920];
            let x = row.iter().position(|&v| v > 160)?;
            let end = row.iter().rposition(|&v| v > 160)?;
            let width = if i == 5 { 8 } else { 24 };
            (end + 1 == x + width && row[x..=end].iter().all(|&v| v > 160)).then_some(x as i32)
        }))
    }

    fn phase(self, right: Target) -> Option<usize> {
        let mut votes = [0u8; 240];
        let mut stripe = None;
        for (i, (l, r)) in self.0.into_iter().zip(right.0).enumerate() {
            if let (Some(a), Some(b)) = (l, r) {
                // Nominal disparity of the simulated plane; tolerate only two pixels.
                let delta = (a - b - 80).rem_euclid(1920);
                let block = (delta + 4) / 8;
                if (delta - 8 * block).abs() <= 2 {
                    let phase = block as usize % 240;
                    if i == 5 {
                        stripe = Some(phase);
                    } else {
                        votes[phase] += 1;
                    }
                }
            }
        }
        stripe.filter(|&s| votes[s] >= 4)
    }
}

// Full-image oracle for reports only. Never used to rank hypotheses.
fn pixel_errors(left: &[u8], right: &[u8]) -> usize {
    left.as_chunks::<1920>()
        .0
        .iter()
        .zip(right.as_chunks::<1920>().0)
        .map(|(l, r)| {
            l[80..]
                .iter()
                .copied()
                .chain(std::iter::repeat_n(128, 80))
                .zip(r)
                .filter(|(a, b)| a != *b)
                .count()
        })
        .sum()
}

#[derive(Default)]
pub struct Recovery {
    decoder: Decoder,
    // Only the phase count survives a failure. Never retain failed frame bytes.
    prior: Option<usize>,
    candidates: Vec<(usize, Decoder)>,
    last: Option<(u32, usize)>,
    previous: Option<u32>,
    header: Vec<u8>,
    verified: bool,
}

impl Recovery {
    pub fn fault(&mut self) {
        let old = self.prior.unwrap_or(self.decoder.pending_blocks());
        *self = Self {
            prior: Some(old),
            ..Self::default()
        };
    }

    pub fn observe(&mut self, raw: &[u8], pts: u32, left: Option<&[u8]>) {
        let header = &raw[..raw.len().min(328)];
        if let Some(p) = self.previous
            && (!(15000..=25000).contains(&pts.wrapping_sub(p)) || header != self.header)
        {
            self.fault();
        }
        self.previous = Some(pts);
        if self.header != header {
            self.header = header.to_vec();
        }
        let target = left.map(Target::read);
        if self.prior.is_none() {
            let before = self.decoder.pending_blocks();
            match self.decoder.decode(raw, pts) {
                Ok(gray) => {
                    let right = Target::read(&gray);
                    if target.and_then(|l| l.phase(right)) == Some(0) {
                        println!(
                            "pts={pts} verified first={} pending={} pixel_errors={}",
                            right.0[0].unwrap_or(-1),
                            self.decoder.pending_blocks(),
                            pixel_errors(left.unwrap(), &gray)
                        );
                        self.verified = true;
                        return;
                    }
                    if !self.verified {
                        println!("pts={pts} hold warmup");
                        return;
                    }
                    self.fault();
                    self.prior = Some(before);
                }
                Err(reason) => {
                    self.fault();
                    self.prior = Some(before);
                    println!("pts={pts} error prior={before} {reason}");
                    return;
                }
            }
        }
        let old = self.prior.unwrap();
        let mut winners = Vec::new();
        let mut inferred = None;
        self.candidates.retain_mut(|(phase, decoder)| {
            if let Ok(gray) = decoder.decode(raw, pts) {
                let right = Target::read(&gray);
                let residual = target.and_then(|l| l.phase(right));
                if residual == Some(0) {
                    winners.push((*phase, right, gray));
                }
                if *phase == 0 {
                    inferred = residual;
                }
                true
            } else {
                false
            }
        });
        if let [(phase, right, gray)] = winners.as_slice() {
            if let Some((prev, winner)) = self.last
                && *phase == winner
                && (15000..=25000).contains(&pts.wrapping_sub(prev))
            {
                self.decoder = self.candidates.drain(..).find(|c| c.0 == winner).unwrap().1;
                self.verified = true;
                self.prior = None;
                self.last = None;
                println!(
                    "pts={pts} recovered={winner} verified first={} pending={} pixel_errors={}",
                    right.0[0].unwrap_or(-1),
                    self.decoder.pending_blocks(),
                    pixel_errors(left.unwrap(), gray)
                );
                return;
            }
            self.last = Some((pts, *phase));
            println!("pts={pts} hold tentative={phase}");
            return;
        }
        self.last = None;
        self.candidates.clear();
        if inferred.is_none()
            && let Ok(gray) = Decoder::default().decode(raw, pts)
        {
            inferred = target.and_then(|l| l.phase(Target::read(&gray)));
        }
        let mut phases = vec![0, old, old + 1, old + 2];
        phases.extend(inferred);
        phases.sort_unstable();
        phases.dedup();
        for phase in phases {
            if let Ok(candidate) = Decoder::trial_from_tail(raw, pts, phase) {
                self.candidates.push((phase, candidate));
            }
        }
        println!("pts={pts} hold candidates={}", self.candidates.len());
    }
}
