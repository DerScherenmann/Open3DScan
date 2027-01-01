//! Experimental Raptor FW 1.5.9 IR1 1920x1200 RLE, not generic UVC.
//! Expects ordered, complete UVC payloads, not arbitrary USB fragments.
//! A framed image still requires exact RLE decoding before integration.

#[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
pub mod control;
// Pure decoder also available for deterministic RAW replay without USB.
pub mod ir2;
#[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
pub mod negotiation;
#[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
pub mod queue;
#[cfg(all(target_os = "linux", feature = "experimental-ir1-bulk"))]
pub mod stereo;

const MAX_FRAME: usize = 4_608_000;

/// Experimental paired geometry. Never changes the negotiated USB format.
pub fn requested_geometry() -> Option<crate::traits::PrecisionGeometry> {
    precision_requested(std::env::var("ODS_RAPTOR_PRECISION").ok().as_deref())
}

pub fn joint_requested() -> bool {
    requested_geometry() == Some(crate::traits::PrecisionGeometry::JointV1)
}

fn precision_requested(selector: Option<&str>) -> Option<crate::traits::PrecisionGeometry> {
    use crate::traits::PrecisionGeometry;
    match selector {
        Some("JOINT") => Some(PrecisionGeometry::JointV1),
        Some("LINES") => Some(PrecisionGeometry::LinesV2),
        // Only the explicitly selected direct transport supplies IR1 low bits.
        None | Some("PROFILE") => Some(PrecisionGeometry::ProfileV3),
        _ => None,
    }
}

#[derive(Debug, PartialEq)]
pub enum Fault {
    Framing,
    MissingEnd,
    TooLarge,
}

#[derive(Default)]
enum Phase {
    #[default]
    SeekEnd,
    Ready(u8),
    Reading(u8, u32),
}

pub struct Ir1Assembler {
    phase: Phase,
    data: Vec<u8>,
}

impl Default for Ir1Assembler {
    fn default() -> Self {
        Self {
            phase: Phase::SeekEnd,
            data: Vec::with_capacity(MAX_FRAME),
        }
    }
}

impl Ir1Assembler {
    /// Call on every failed transfer, known gap, or stream restart.
    pub fn reset(&mut self) {
        self.phase = Phase::SeekEnd;
        self.data.clear();
    }

    /// On MissingEnd the first payload of the next frame is already retained.
    /// All other failures require a new short EOF before collecting data.
    pub fn push(&mut self, p: &[u8]) -> Result<Option<&[u8]>, Fault> {
        if p.len() < 12 || p[0] != 12 || p[1] & 0xfc != 0x8c {
            self.reset();
            return Err(Fault::Framing);
        }
        let eof = p[1] & 2 != 0;
        if (eof && p[12..] != [0; 4]) || (!eof && p.len() != 12_288) {
            self.reset();
            return Err(Fault::Framing);
        }
        let id = p[1] & 1;
        let pts = u32::from_le_bytes(p[2..6].try_into().unwrap());
        let mut missed = false;
        match self.phase {
            Phase::SeekEnd => {
                if eof {
                    self.phase = Phase::Ready(id ^ 1);
                }
                return Ok(None);
            }
            Phase::Ready(next) if next == id && !eof => self.data.clear(),
            Phase::Reading(old, stamp) if old == id && stamp == pts => {}
            Phase::Reading(old, stamp) if old != id && stamp != pts && !eof => {
                self.data.clear();
                missed = true;
            }
            _ => {
                self.reset();
                if eof {
                    self.phase = Phase::Ready(id ^ 1);
                }
                return Err(Fault::Framing);
            }
        }
        if self.data.len() + p.len() - 12 > MAX_FRAME {
            self.reset();
            return Err(Fault::TooLarge);
        }
        self.data.extend_from_slice(&p[12..]);
        if eof {
            self.phase = Phase::Ready(id ^ 1);
            return Ok(Some(&self.data));
        }
        self.phase = Phase::Reading(id, pts);
        if missed {
            return Err(Fault::MissingEnd);
        }
        Ok(None)
    }
}

#[cfg(test)]
mod tests;
