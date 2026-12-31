//! Exact matching for the two Raptor UVC presentation clocks, not V4L2 timestamps.
use std::collections::VecDeque;
pub mod receive;
const LIMIT: usize = 4;
#[derive(Clone, Copy)]
pub enum Eye {
    Left,
    Right,
}
struct Entry<T> {
    pts: u32,
    receipt: i64,
    data: T,
}
/// One instance per continuous stream epoch. Replace on restart or clock reset.
/// Supply complete decoded frames in order per camera. Receipt is only a
/// freshness guard; never infer exposure from arrival order across cameras.
pub struct Pairs<T> {
    queues: [VecDeque<Entry<T>>; 2],
    last: [Option<u32>; 2],
    discarded: u64,
}
impl<T> Default for Pairs<T> {
    fn default() -> Self {
        Self {
            queues: std::array::from_fn(|_| VecDeque::with_capacity(LIMIT)),
            last: [None; 2],
            discarded: 0,
        }
    }
}
impl<T> Pairs<T> {
    pub fn discarded(&self) -> u64 {
        self.discarded
    }
    pub fn push(&mut self, eye: Eye, pts: u32, receipt: i64, data: T) -> Option<[T; 2]> {
        let i = eye as usize;
        if self.last[i].is_some_and(|p| pts.wrapping_sub(p) as i32 <= 0) {
            self.discarded += 1;
            return None;
        }
        self.last[i] = Some(pts);
        if self.queues[i].len() == LIMIT {
            self.queues[i].pop_front();
            self.discarded += 1;
        }
        self.queues[i].push_back(Entry { pts, receipt, data });
        let [a, b] = &mut self.queues;
        loop {
            let (left, right) = (a.front()?, b.front()?);
            if left.pts == right.pts {
                let l = a.pop_front().unwrap();
                let r = b.pop_front().unwrap();
                if l.receipt.abs_diff(r.receipt) > 40_000 {
                    self.discarded += 2;
                    return None;
                }
                return Some([l.data, r.data]);
            }
            if (left.pts.wrapping_sub(right.pts) as i32) < 0 {
                a.pop_front();
            } else {
                b.pop_front();
            }
            self.discarded += 1;
        }
    }
}
#[cfg(test)]
mod tests;
