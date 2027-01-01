//! Passive uvcvideo metadata queue. Never change controls or negotiate a format.
use super::*;
use std::{fs, path::PathBuf};

// Each packed UVCH record starts with 8 bytes of host time and 2 of USB SOF.
fn parse_pts(mut bytes: &[u8]) -> Option<u32> {
    let mut stamp = None;
    while !bytes.is_empty() {
        let len = *bytes.get(10)? as usize;
        let header = bytes.get(10..10 + len)?;
        let flags = *header.get(1)?;
        // ERR invalidates the entire frame; PTS is mandatory, SCR optional.
        if flags & 0x44 != 0x04 || len != if flags & 8 == 0 { 6 } else { 12 } {
            return None;
        }
        let current = (flags & 1, u32::from_le_bytes(header[2..6].try_into().ok()?));
        if stamp.replace(current).is_some_and(|prior| prior != current) {
            return None;
        }
        bytes = &bytes[10 + len..];
    }
    stamp.map(|(_, pts)| pts)
}

const BUFFERS: usize = 4;
const BUF_ERROR: u32 = 0x40;

#[derive(Default)]
struct Pending([Option<(u32, Option<u32>)>; BUFFERS]);

impl Pending {
    fn drain(
        &mut self,
        video: u32,
        flags: u32,
        mut next: impl FnMut() -> io::Result<(u32, Option<u32>)>,
    ) -> io::Result<Option<u32>> {
        for _ in 0..BUFFERS {
            match next() {
                Ok((sequence, pts)) => self.insert(video, sequence, pts),
                Err(e) if repoll_dequeue(&e) => break,
                Err(e) => return Err(e),
            }
        }
        Ok(self.take(video, flags))
    }

    fn insert(&mut self, video: u32, sequence: u32, pts: Option<u32>) {
        if sequence.wrapping_sub(video) >= BUFFERS as u32 {
            return;
        }
        let slot = &mut self.0[sequence as usize % BUFFERS];
        // Keep a negative entry on conflict so another duplicate cannot revive it.
        match slot {
            Some((seq, prior)) if *seq == sequence => {
                if *prior != pts {
                    *prior = None;
                }
            }
            _ => *slot = Some((sequence, pts)),
        }
    }

    fn take(&mut self, video: u32, flags: u32) -> Option<u32> {
        let mut result = None;
        for slot in &mut self.0 {
            if let Some((seq, pts)) = *slot {
                if seq == video && flags & BUF_ERROR == 0 {
                    result = pts;
                }
                if seq == video || seq.wrapping_sub(video) >= BUFFERS as u32 {
                    *slot = None;
                }
            }
        }
        result
    }
}

fn sibling(video: &Path) -> Option<PathBuf> {
    if fs::read_to_string(video.join("index")).ok()?.trim() != "0" {
        return None;
    }
    let mut found = None;
    for entry in fs::read_dir(video.parent()?).ok()? {
        let entry = entry.ok()?;
        let name = entry.file_name();
        if name
            .to_str()?
            .strip_prefix("video")
            .and_then(|n| n.parse::<u32>().ok())
            .is_none()
        {
            continue;
        }
        if fs::read_to_string(entry.path().join("index")).ok()?.trim() == "1" {
            if found.is_some() {
                return None;
            }
            found = Some(entry.path());
        }
    }
    found
}

// Resolve the open fd, not a guessed /dev/videoN+1 or a possibly aliased path.
fn sys_node(file: &File) -> Option<PathBuf> {
    use std::os::unix::fs::{FileTypeExt, MetadataExt};
    let stat = file.metadata().ok()?;
    let dev = stat.rdev();
    // Linux video4linux major 81, minors 0..255.
    if !stat.file_type().is_char_device() || dev >> 8 != 81 {
        return None;
    }
    fs::canonicalize(format!("/sys/dev/char/81:{}", dev & 255)).ok()
}

const META_CAPTURE: u32 = 13;

fn meta_buffer(index: u32) -> V4l2Buffer {
    let mut buf = zero_v4l2_buffer(index);
    buf.type_ = META_CAPTURE;
    buf
}

fn buffer_pts(flags: u32, bytes: &[u8]) -> Option<u32> {
    if flags & BUF_ERROR != 0 {
        return None;
    }
    parse_pts(bytes)
}

pub(super) struct Companion {
    file: File,
    mappings: Vec<(*mut c_void, usize)>,
    streaming: bool,
    pending: Pending,
}

impl Companion {
    pub(super) fn start(video: &File) -> Option<Self> {
        use std::os::unix::fs::OpenOptionsExt;
        let path = sibling(&sys_node(video)?)?;
        // uvcvideo rejects a read-only shared mapping with EINVAL. As with
        // image buffers, map read/write but only inspect the dequeued bytes.
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(O_NONBLOCK)
            .open(Path::new("/dev").join(path.file_name()?))
            .ok()?;
        if sys_node(&file)? != path {
            return None;
        }
        let fd = file.as_raw_fd();
        let mut fmt = zero_v4l2_format();
        fmt.type_ = META_CAPTURE;
        // v4l2_format union: meta.dataformat occupies the first u32 of pix.
        if unsafe { ioctl(fd, VIDIOC_G_FMT, &mut fmt) } < 0
            || fmt.type_ != META_CAPTURE
            || fmt.pix.width != u32::from_le_bytes(*b"UVCH")
        {
            return None;
        }
        let mut req = V4l2RequestBuffers {
            count: BUFFERS as u32,
            type_: META_CAPTURE,
            memory: V4L2_MEMORY_MMAP,
            capabilities: 0,
            flags: 0,
            reserved: [0; 3],
        };
        if unsafe { ioctl(fd, VIDIOC_REQBUFS, &mut req) } < 0
            || !(1..=BUFFERS as u32).contains(&req.count)
        {
            return None;
        }
        let mut queue = Self {
            file,
            mappings: Vec::with_capacity(BUFFERS),
            streaming: false,
            pending: Pending::default(),
        };
        for i in 0..req.count {
            let mut buf = meta_buffer(i);
            if unsafe { ioctl(fd, VIDIOC_QUERYBUF, &mut buf) } < 0
                || !(1..=65536).contains(&buf.length)
            {
                return None;
            }
            let len = buf.length as usize;
            let addr = unsafe {
                mmap(
                    ptr::null_mut(),
                    len,
                    PROT_READ | PROT_WRITE,
                    MAP_SHARED,
                    fd,
                    buf.m_offset as i64,
                )
            };
            if addr == MAP_FAILED {
                return None;
            }
            queue.mappings.push((addr, len));
            if addr.is_null() || unsafe { ioctl(fd, VIDIOC_QBUF, &mut buf) } < 0 {
                return None;
            }
        }
        let mut kind = META_CAPTURE;
        if unsafe { ioctl(fd, VIDIOC_STREAMON, &mut kind) } < 0 {
            return None;
        }
        queue.streaming = true;
        Some(queue)
    }

    pub(super) fn pts(&mut self, video: &V4l2Buffer) -> io::Result<Option<u32>> {
        let fd = self.file.as_raw_fd();
        let mappings = &self.mappings;
        self.pending.drain(video.sequence, video.flags, || {
            let mut buf = meta_buffer(0);
            if unsafe { ioctl(fd, VIDIOC_DQBUF, &mut buf) } < 0 {
                return Err(io::Error::last_os_error());
            }
            let &(addr, len) = mappings
                .get(buf.index as usize)
                .ok_or(io::ErrorKind::InvalidData)?;
            let used = buf.bytesused as usize;
            if used > len {
                return Err(io::ErrorKind::InvalidData.into());
            }
            // DQBUF grants access until QBUF. Only copy the parsed scalar out.
            let bytes = unsafe { std::slice::from_raw_parts(addr.cast::<u8>(), used) };
            let entry = (buf.sequence, buffer_pts(buf.flags, bytes));
            if unsafe { ioctl(fd, VIDIOC_QBUF, &mut buf) } < 0 {
                return Err(io::Error::other("UVCH requeue failed"));
            }
            Ok(entry)
        })
    }
}

impl Drop for Companion {
    fn drop(&mut self) {
        if self.streaming {
            let mut kind = META_CAPTURE;
            let _ = unsafe { ioctl(self.file.as_raw_fd(), VIDIOC_STREAMOFF, &mut kind) };
        }
        cleanup_mmap(&self.mappings);
        // The private fd closes here, releasing buffers even after partial setup.
    }
}

#[cfg(test)]
mod tests;
