//! Version 2 selections may reference a burst stem instead of a single RAW file.
//! Exactly 16 numbered siblings belong to a stem; directory contents never select frames.
use super::*;

use super::super::burst::N as COUNT;

// Check the transport timeline on both write and reopen, not just filenames.
#[derive(Default)]
struct Order {
    previous: Option<[(i64, u32); 2]>,
    timestamps: Vec<u64>,
    identity: Option<Value>,
}

impl Order {
    fn accept(&mut self, meta: &Value, frames: [&RawRecord; 2]) -> Result<(), String> {
        let acq = &meta["acquisition"];
        let identity = json!([
            meta["session"],
            acq["basis"],
            acq["driver_precision"],
            acq["transport"]
        ]);
        if self.identity.get_or_insert_with(|| identity.clone()) != &identity {
            return Err("CBR1: inconsistent burst session".into());
        }
        let current = frames.map(|r| (r.timestamp_us, r.sequence));
        if let Some(last) = self.previous {
            for ((ts, seq), (prev, old)) in current.into_iter().zip(last) {
                if ts <= prev || !(1..=i32::MAX as u32).contains(&seq.wrapping_sub(old)) {
                    return Err("CBR1: repeated or unordered stereo pair".into());
                }
            }
        }
        if let Some(pts) = acq["eyes"][0]["uvc_pts"].as_u64() {
            if self.timestamps.contains(&pts) {
                return Err("CBR1: repeated UVC PTS".into());
            }
            self.timestamps.push(pts);
        }
        self.previous = Some(current);
        Ok(())
    }
}

pub(super) struct Pending {
    pub slot: usize,
    pub stem: String,
    pub written: usize,
    order: Order,
}

pub(super) fn version(slots: &[Option<String>; 9]) -> u8 {
    if slots.iter().flatten().any(|s| is_burst(s)) {
        2
    } else {
        1
    }
}

pub(super) fn is_burst(name: &str) -> bool {
    name.starts_with("burst-")
}

pub(super) fn member(name: &str, index: usize) -> String {
    if is_burst(name) {
        format!("{name}-{index:02}.raptor-raw")
    } else {
        name.to_owned()
    }
}

pub(super) fn tag(stem: &str, index: usize) -> Value {
    json!({"id":stem,"index":index,"count":COUNT})
}

impl Archive {
    pub fn cancel_burst(&mut self) {
        if let Some(p) = self.pending.take() {
            for i in 0..p.written {
                let _ = fs::remove_file(self.dir.join(member(&p.stem, i)));
            }
        }
    }

    pub fn frame_count(&self, slot: usize) -> usize {
        match self.slots.get(slot).and_then(Option::as_deref) {
            None => 0,
            Some(s) if is_burst(s) => COUNT,
            Some(_) => 1,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn save_burst_member(
        &mut self,
        frame: &Input,
        blobs: &[(u32, Vec<u8>)],
        context: &Value,
        pose: (&CalibrationPoseCapture, &Value),
        summary: &CapturedPoseSummary,
        laser: &LaserBoardEvaluation,
        index: usize,
    ) -> Result<(), String> {
        let slot = summary.slot_index;
        if index == 0 {
            self.cancel_burst();
            if slot >= self.slots.len() {
                return Err("Invalid CBR1 slot".into());
            }
            self.revision += 1;
            let session = self
                .dir
                .file_name()
                .and_then(|s| s.to_str())
                .ok_or("Missing CBR1 session")?;
            self.pending = Some(Pending {
                slot,
                stem: format!("burst-{:02}-{session}-{:04}", slot + 1, self.revision),
                written: 0,
                order: Order::default(),
            });
        }
        let result = (|| {
            let pending = self
                .pending
                .as_mut()
                .filter(|p| p.slot == slot && p.written == index && index < COUNT)
                .ok_or("Unexpected CBR1 burst index")?;
            let stem = pending.stem.clone();
            let (pair, meta) = Self::prepare(
                frame,
                blobs,
                context,
                pose,
                summary,
                laser,
                Some(tag(&stem, index)),
            )?;
            pending.order.accept(&meta, [&pair[0].0, &pair[1].0])?;
            self.write_pair(
                &member(&stem, index),
                pair,
                blobs,
                &meta,
                frame.sample.as_ref(),
            )
            .map_err(|e| e.to_string())?;
            self.pending.as_mut().unwrap().written += 1;
            if index + 1 == COUNT {
                self.validate_burst(slot, &stem)
                    .map_err(|e| e.to_string())?;
                let mut next = self.slots.clone();
                next[slot] = Some(stem);
                self.update(next).map_err(|e| e.to_string())?;
                self.pending = None;
            }
            Ok(())
        })();
        if result.is_err() {
            self.cancel_burst();
        }
        result
    }

    pub(super) fn validate_burst(&self, slot: usize, stem: &str) -> io::Result<()> {
        let mut order = Order::default();
        for index in 0..COUNT {
            let (meta, _, raw) = self.read_selected(slot, stem, index)?;
            order
                .accept(&meta, [&raw[0], &raw[1]])
                .map_err(io::Error::other)?;
        }
        Ok(())
    }
}
