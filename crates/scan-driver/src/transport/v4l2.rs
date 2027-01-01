//! Minimal zero-dependency Linux V4L2 mmap camera capture for CR-Scan Raptor streams.

mod metadata;

use std::ffi::c_void;
use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::path::Path;
use std::ptr;

const VIDIOC_G_FMT: u64 = 0xc0d0_5604;
const VIDIOC_S_FMT: u64 = 0xc0d0_5605;
const VIDIOC_REQBUFS: u64 = 0xc014_5608;
const VIDIOC_QUERYBUF: u64 = 0xc058_5609;
const VIDIOC_QBUF: u64 = 0xc058_560f;
const VIDIOC_DQBUF: u64 = 0xc058_5611;
const VIDIOC_STREAMON: u64 = 0x4004_5612;
const VIDIOC_STREAMOFF: u64 = 0x4004_5613;
const VIDIOC_S_PARM: u64 = 0xc0cc_5616;
const VIDIOC_S_CTRL: u64 = 0xc008_561c;
pub const V4L2_CID_GAIN: u32 = 0x0098_0913;
pub const V4L2_CID_EXPOSURE_ABSOLUTE: u32 = 0x009a_0902;

const V4L2_BUF_TYPE_VIDEO_CAPTURE: u32 = 1;
const V4L2_MEMORY_MMAP: u32 = 1;
const PROT_READ: i32 = 0x1;
const PROT_WRITE: i32 = 0x2;
const MAP_SHARED: i32 = 0x01;
const MAP_FAILED: *mut c_void = !0usize as *mut c_void;

pub const FOURCC_GREY: u32 = u32::from_le_bytes(*b"GREY");
pub const FOURCC_YUYV: u32 = u32::from_le_bytes(*b"YUYV");
pub const FOURCC_MJPG: u32 = u32::from_le_bytes(*b"MJPG");

pub fn fourcc_to_string(fourcc: u32) -> String {
    let b = fourcc.to_le_bytes();
    String::from_utf8_lossy(&b).to_string()
}

#[repr(C)]
#[derive(Clone, Copy)]
struct V4l2PixFormat {
    width: u32,
    height: u32,
    pixelformat: u32,
    field: u32,
    bytesperline: u32,
    sizeimage: u32,
    colorspace: u32,
    priv_: u32,
    flags: u32,
    encoding: u32,
    quantization: u32,
    xfer_func: u32,
}

#[repr(C)]
struct V4l2Format {
    type_: u32,
    _pad: u32,
    pix: V4l2PixFormat,
    _raw_tail: [u8; 200 - 48],
}

#[repr(C)]
struct V4l2StreamParm {
    type_: u32,
    capability: u32,
    capturemode: u32,
    tpf_numerator: u32,
    tpf_denominator: u32,
    _tail: [u8; 204 - 20],
}

#[repr(C)]
struct V4l2RequestBuffers {
    count: u32,
    type_: u32,
    memory: u32,
    capabilities: u32,
    flags: u8,
    reserved: [u8; 3],
}

#[repr(C)]
struct V4l2Buffer {
    index: u32,
    type_: u32,
    bytesused: u32,
    flags: u32,
    field: u32,
    _pad0: u32,
    tv_sec: i64,
    tv_usec: i64,
    timecode: [u32; 4],
    sequence: u32,
    memory: u32,
    m_offset: u64,
    length: u32,
    reserved2: u32,
    request_fd: i32,
    _pad1: u32,
}

#[repr(C)]
struct V4l2Control {
    id: u32,
    value: i32,
}

#[repr(C)]
struct PollFd {
    fd: i32,
    events: i16,
    revents: i16,
}

const POLLIN: i16 = 0x0001;

unsafe extern "C" {
    fn ioctl(fd: i32, request: u64, ...) -> i32;
    fn poll(fds: *mut PollFd, nfds: u64, timeout: i32) -> i32;
    fn mmap(
        addr: *mut c_void,
        length: usize,
        prot: i32,
        flags: i32,
        fd: i32,
        offset: i64,
    ) -> *mut c_void;
    fn munmap(addr: *mut c_void, length: usize) -> i32;
}

#[derive(Debug, Clone, Copy)]
pub struct StreamFormat {
    pub width: u32,
    pub height: u32,
    pub pixelformat: u32,
    pub bytesperline: u32,
    pub sizeimage: u32,
}

#[derive(Debug, Clone)]
pub struct CapturedFrame {
    pub format: StreamFormat,
    pub sequence: u32,
    /// Unscaled device PTS, only from UVCH metadata with this kernel sequence.
    pub uvc_pts: Option<u32>,
    /// Kernel V4L2 timestamp, NOT a known device exposure clock.
    pub timestamp_us: i64,
    /// CLOCK_MONOTONIC sampled immediately after DQBUF, before copy/decode.
    pub host_receipt_us: i64,
    pub transport_flags: u32,
    pub data: Vec<u8>,
}

pub struct V4l2Camera {
    file: File,
    raptor_metadata: bool,
}

fn repoll_dequeue(error: &io::Error) -> bool {
    matches!(error.kind(), io::ErrorKind::Interrupted | io::ErrorKind::WouldBlock)
}

const O_NONBLOCK: i32 = 0o4000; // Linux x86_64/aarch64

impl V4l2Camera {
    /// Opt in for continuous capture only. No device access until streaming.
    pub(crate) fn enable_raptor_metadata(&mut self) {
        self.raptor_metadata = true;
    }

    // poll readiness can go stale. Live Stop must never join a blocking DQBUF.
    // Leave synchronous capture_frames and control descriptors blocking.
    pub(crate) fn open_streaming(path: &Path) -> io::Result<Self> {
        use std::os::unix::fs::OpenOptionsExt;
        let file = OpenOptions::new().read(true).write(true).custom_flags(O_NONBLOCK).open(path)?;
        Ok(Self { file, raptor_metadata: false })
    }

    pub fn open(path: &Path) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        Ok(Self { file, raptor_metadata: false })
    }

    pub fn set_ctrl(&self, id: u32, value: i32) -> io::Result<()> {
        let mut ctrl = V4l2Control { id, value };
        let ret = unsafe { ioctl(self.file.as_raw_fd(), VIDIOC_S_CTRL, &mut ctrl) };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }

    pub fn set_gain(&self, gain: u32) -> io::Result<()> {
        self.set_ctrl(V4L2_CID_GAIN, gain as i32)
    }

    pub fn set_exposure_absolute(&self, exposure_us: u32) -> io::Result<()> {
        self.set_ctrl(V4L2_CID_EXPOSURE_ABSOLUTE, exposure_us as i32)
    }

    pub fn get_format(&self) -> io::Result<StreamFormat> {
        let mut fmt = zero_v4l2_format();
        fmt.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        let ret = unsafe { ioctl(self.file.as_raw_fd(), VIDIOC_G_FMT, &mut fmt) };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(StreamFormat {
            width: fmt.pix.width,
            height: fmt.pix.height,
            pixelformat: fmt.pix.pixelformat,
            bytesperline: fmt.pix.bytesperline,
            sizeimage: fmt.pix.sizeimage,
        })
    }

    pub fn set_format(
        &self,
        width: u32,
        height: u32,
        pixelformat: u32,
    ) -> io::Result<StreamFormat> {
        let mut fmt = zero_v4l2_format();
        fmt.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.pix.width = width;
        fmt.pix.height = height;
        fmt.pix.pixelformat = pixelformat;
        let ret = unsafe { ioctl(self.file.as_raw_fd(), VIDIOC_S_FMT, &mut fmt) };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(StreamFormat {
            width: fmt.pix.width,
            height: fmt.pix.height,
            pixelformat: fmt.pix.pixelformat,
            bytesperline: fmt.pix.bytesperline,
            sizeimage: fmt.pix.sizeimage,
        })
    }

    /// Request a target capture frame rate (e.g., `50` fps at `1920x1200` or `60` fps at `1520x1200`).
    /// Returns the actual `(numerator, denominator)` accepted by the camera.
    pub fn set_fps(&self, fps: u32) -> io::Result<(u32, u32)> {
        let mut parm: V4l2StreamParm = unsafe { std::mem::zeroed() };
        parm.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parm.tpf_numerator = 1;
        parm.tpf_denominator = fps.max(1);
        let ret = unsafe { ioctl(self.file.as_raw_fd(), VIDIOC_S_PARM, &mut parm) };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok((parm.tpf_numerator, parm.tpf_denominator))
    }

    /// Stream and capture `count` frames via V4L2 mmap, cleanly stopping streaming afterward.
    pub fn capture_frames(&self, count: usize) -> io::Result<Vec<CapturedFrame>> {
        let format = self.get_format()?;
        let fd = self.file.as_raw_fd();

        let mut req = V4l2RequestBuffers {
            count: 4,
            type_: V4L2_BUF_TYPE_VIDEO_CAPTURE,
            memory: V4L2_MEMORY_MMAP,
            capabilities: 0,
            flags: 0,
            reserved: [0; 3],
        };
        if unsafe { ioctl(fd, VIDIOC_REQBUFS, &mut req) } < 0 {
            return Err(io::Error::last_os_error());
        }

        let mut mappings: Vec<(*mut c_void, usize)> = Vec::new();
        for i in 0..req.count {
            let mut buf = zero_v4l2_buffer(i);
            if unsafe { ioctl(fd, VIDIOC_QUERYBUF, &mut buf) } < 0 {
                cleanup_mmap(&mappings);
                return Err(io::Error::last_os_error());
            }
            let ptr = unsafe {
                mmap(
                    ptr::null_mut(),
                    buf.length as usize,
                    PROT_READ | PROT_WRITE,
                    MAP_SHARED,
                    fd,
                    buf.m_offset as i64,
                )
            };
            if ptr == MAP_FAILED {
                cleanup_mmap(&mappings);
                return Err(io::Error::last_os_error());
            }
            mappings.push((ptr, buf.length as usize));

            if unsafe { ioctl(fd, VIDIOC_QBUF, &mut buf) } < 0 {
                cleanup_mmap(&mappings);
                return Err(io::Error::last_os_error());
            }
        }

        let mut stream_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if unsafe { ioctl(fd, VIDIOC_STREAMON, &mut stream_type) } < 0 {
            cleanup_mmap(&mappings);
            return Err(io::Error::last_os_error());
        }

        let mut frames = Vec::with_capacity(count);
        for _ in 0..count {
            let mut buf = zero_v4l2_buffer(0);
            if unsafe { ioctl(fd, VIDIOC_DQBUF, &mut buf) } < 0 {
                let _ = unsafe { ioctl(fd, VIDIOC_STREAMOFF, &mut stream_type) };
                cleanup_mmap(&mappings);
                return Err(io::Error::last_os_error());
            }
            let (ptr, map_len) = mappings[buf.index as usize];
            let used = (buf.bytesused as usize).min(map_len);
            let slice = unsafe { std::slice::from_raw_parts(ptr as *const u8, used) };
            frames.push(CapturedFrame {
                format,
                sequence: buf.sequence,
                uvc_pts: None,
                timestamp_us: buf.tv_sec * 1_000_000 + buf.tv_usec,
                host_receipt_us: crate::traits::monotonic_us(),
                transport_flags: buf.flags,
                data: slice.to_vec(),
            });
            if unsafe { ioctl(fd, VIDIOC_QBUF, &mut buf) } < 0 {
                break;
            }
        }

        let _ = unsafe { ioctl(fd, VIDIOC_STREAMOFF, &mut stream_type) };
        cleanup_mmap(&mappings);
        // Release the buffers so this fd can be re-configured/re-streamed; leaving
        // them allocated makes a subsequent S_FMT/REQBUFS return EBUSY.
        self.release_capture_buffers();
        Ok(frames)
    }

    /// Release all mmap capture buffers so the fd can stream again: while
    /// buffers are still allocated, `S_FMT`/`REQBUFS` return `EBUSY`.
    fn release_capture_buffers(&self) {
        let mut req = V4l2RequestBuffers {
            count: 0,
            type_: V4L2_BUF_TYPE_VIDEO_CAPTURE,
            memory: V4L2_MEMORY_MMAP,
            capabilities: 0,
            flags: 0,
            reserved: [0; 3],
        };
        let _ = unsafe { ioctl(self.file.as_raw_fd(), VIDIOC_REQBUFS, &mut req) };
    }

    /// Continuous zero-churn V4L2 mmap streaming loop until `stop` becomes `true`.
    ///
    /// Keeps the 4 kernel mmap ring buffers active without per-frame `STREAMON`/`STREAMOFF`
    /// overhead, delivering full 50/60 fps camera frames to `on_frame`.
    pub fn stream_loop(
        &self,
        stop: &std::sync::atomic::AtomicBool,
        mut on_frame: impl FnMut(CapturedFrame),
    ) -> io::Result<()> {
        self.stream_recycling(stop, |frame| {
            on_frame(CapturedFrame {
                data: std::mem::take(&mut frame.data),
                ..*frame
            });
        })
    }

    /// The callback may take the payload. Otherwise reuse its allocation for
    /// the next DQBUF. No mmap reference survives QBUF or crosses threads.
    pub(crate) fn stream_recycling(
        &self,
        stop: &std::sync::atomic::AtomicBool,
        mut on_frame: impl FnMut(&mut CapturedFrame),
    ) -> io::Result<()> {
        use std::sync::atomic::Ordering;

        let format = self.get_format()?;
        let fd = self.file.as_raw_fd();

        let mut req = V4l2RequestBuffers {
            count: 4,
            type_: V4L2_BUF_TYPE_VIDEO_CAPTURE,
            memory: V4L2_MEMORY_MMAP,
            capabilities: 0,
            flags: 0,
            reserved: [0; 3],
        };
        if unsafe { ioctl(fd, VIDIOC_REQBUFS, &mut req) } < 0 {
            return Err(io::Error::last_os_error());
        }

        let mut mappings: Vec<(*mut c_void, usize)> = Vec::new();
        for i in 0..req.count {
            let mut buf = zero_v4l2_buffer(i);
            if unsafe { ioctl(fd, VIDIOC_QUERYBUF, &mut buf) } < 0 {
                cleanup_mmap(&mappings);
                return Err(io::Error::last_os_error());
            }
            let ptr = unsafe {
                mmap(
                    ptr::null_mut(),
                    buf.length as usize,
                    PROT_READ | PROT_WRITE,
                    MAP_SHARED,
                    fd,
                    buf.m_offset as i64,
                )
            };
            if ptr == MAP_FAILED {
                cleanup_mmap(&mappings);
                return Err(io::Error::last_os_error());
            }
            mappings.push((ptr, buf.length as usize));
            if unsafe { ioctl(fd, VIDIOC_QBUF, &mut buf) } < 0 {
                cleanup_mmap(&mappings);
                return Err(io::Error::last_os_error());
            }
        }

        let mut companion = if self.raptor_metadata && !stop.load(Ordering::Relaxed) {
            metadata::Companion::start(&self.file)
        } else {
            None
        };
        let mut stream_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if unsafe { ioctl(fd, VIDIOC_STREAMON, &mut stream_type) } < 0 {
            cleanup_mmap(&mappings);
            return Err(io::Error::last_os_error());
        }

        let mut result = Ok(());
        let mut scratch = Vec::new();
        let mut last_frame = std::time::Instant::now();
        while !stop.load(Ordering::Relaxed) {
            if last_frame.elapsed() > std::time::Duration::from_secs(3) {
                result = Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "no usable camera frames for 3 seconds",
                ));
                break;
            }
            let mut pfd = PollFd {
                fd,
                events: POLLIN,
                revents: 0,
            };
            let ready = unsafe { poll(&mut pfd, 1, 50) };
            if ready == 0 {
                if last_frame.elapsed() > std::time::Duration::from_secs(3) {
                    result = Err(io::Error::new(
                        io::ErrorKind::TimedOut,
                        "no camera frames for 3 seconds",
                    ));
                    break;
                }
                continue;
            }
            if ready < 0 {
                if io::Error::last_os_error().kind() == io::ErrorKind::Interrupted {
                    continue;
                }
                result = Err(io::Error::last_os_error());
                break;
            }
            let mut buf = zero_v4l2_buffer(0);
            if unsafe { ioctl(fd, VIDIOC_DQBUF, &mut buf) } < 0 {
                let error = io::Error::last_os_error();
                if repoll_dequeue(&error) && pfd.revents & POLLIN != 0 {
                    continue;
                }
                result = Err(error);
                break;
            }
            let host_receipt_us = crate::traits::monotonic_us();
            let Some(&(ptr, map_len)) = mappings.get(buf.index as usize) else {
                result = Err(io::Error::other("V4L2 returned an invalid buffer index"));
                break;
            };
            let used = match usable_frame_length(buf.bytesused as usize, map_len, buf.flags) {
                Ok(Some(used)) => Some(used),
                Ok(None) => None,
                Err(error) => {
                    result = Err(error);
                    break;
                }
            };
            let captured = used.map(|used| {
                last_frame = std::time::Instant::now();
                let slice = unsafe { std::slice::from_raw_parts(ptr as *const u8, used) };
                CapturedFrame {
                    format,
                    sequence: buf.sequence,
                    uvc_pts: match companion.as_mut().map(|queue| queue.pts(&buf)) {
                        Some(Ok(pts)) => pts,
                        Some(Err(_)) => {
                            companion = None;
                            None
                        }
                        None => None,
                    },
                    timestamp_us: buf.tv_sec * 1_000_000 + buf.tv_usec,
                    host_receipt_us,
                    transport_flags: buf.flags,
                    data: copy_wire(&mut scratch, slice),
                }
            });
            // Return the kernel mmap buffer to uvcvideo immediately before invoking `on_frame`.
            if unsafe { ioctl(fd, VIDIOC_QBUF, &mut buf) } < 0 {
                result = Err(io::Error::last_os_error());
                // QBUF failure must not discard a payload already received.
                if let Some(mut frame) = captured {
                    on_frame(&mut frame);
                }
                break;
            }
            if let Some(mut frame) = captured {
                on_frame(&mut frame);
                if frame.data.capacity() > scratch.capacity()
                    && frame.data.capacity() <= 4 * 1024 * 1024
                {
                    scratch = frame.data;
                }
            }
        }

        let _ = unsafe { ioctl(fd, VIDIOC_STREAMOFF, &mut stream_type) };
        cleanup_mmap(&mappings);
        result
    }
}

// Do not transfer a large allocation to a tiny error record. Reserve exactly
// on growth so a variable-size MJPG stream cannot double the retained bytes.
fn copy_wire(scratch: &mut Vec<u8>, wire: &[u8]) -> Vec<u8> {
    if scratch.capacity() > wire.len().saturating_mul(2) {
        return wire.to_vec();
    }
    let mut data = std::mem::take(scratch);
    data.clear();
    data.reserve_exact(wire.len());
    data.extend_from_slice(wire);
    data
}

// A driver error marks this frame unusable, not the stream. Never access a
// payload beyond its mapping, even if the driver also marks that frame bad.
fn usable_frame_length(used: usize, mapped: usize, _flags: u32) -> io::Result<Option<usize>> {
    if used > mapped {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "V4L2 payload exceeds mapped buffer",
        ));
    }
    // Archive every observed transport buffer, even ERROR/empty buffers. The
    // consumer rejects them only AFTER the original bytes have reached its sink.
    Ok(Some(used))
}

fn cleanup_mmap(mappings: &[(*mut c_void, usize)]) {
    for &(ptr, len) in mappings {
        unsafe {
            munmap(ptr, len);
        }
    }
}

fn zero_v4l2_format() -> V4l2Format {
    unsafe { std::mem::zeroed() }
}

fn zero_v4l2_buffer(index: u32) -> V4l2Buffer {
    let mut b: V4l2Buffer = unsafe { std::mem::zeroed() };
    b.index = index;
    b.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    b.memory = V4L2_MEMORY_MMAP;
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::{offset_of, size_of};

    #[test]
    fn live_dequeue_repolls_transient_errors_but_not_disconnects() {
        let camera = V4l2Camera::open_streaming(Path::new("/dev/null")).unwrap();
        let info = std::fs::read_to_string(format!("/proc/self/fdinfo/{}", camera.file.as_raw_fd())).unwrap();
        let flags = info.lines().find_map(|s| s.strip_prefix("flags:")).unwrap();
        assert_ne!(u32::from_str_radix(flags.trim(), 8).unwrap() & 0o4000, 0);
        for code in [4, 11] {
            assert!(repoll_dequeue(&io::Error::from_raw_os_error(code)));
        }
        for code in [5, 19] {
            assert!(!repoll_dequeue(&io::Error::from_raw_os_error(code)));
        }
    }

    #[test]
    fn camera_scratch_reuses_one_buffer_without_stale_bytes() {
        let mut scratch = Vec::new();
        let first = copy_wire(&mut scratch, &[9; 1024]);
        let ptr = first.as_ptr();
        scratch = first;
        let next = copy_wire(&mut scratch, &[3; 900]);
        assert_eq!(next.as_ptr(), ptr);
        assert_eq!(next, [3; 900]);
        // A retained archive original cannot be modified by the next dequeue.
        let third = copy_wire(&mut scratch, &[7; 900]);
        assert_ne!(third.as_ptr(), next.as_ptr());
        assert_eq!(next, [3; 900]);
        scratch = third;
        assert_eq!(copy_wire(&mut scratch, &[]).capacity(), 0);
    }

    #[test]
    fn original_flagged_and_empty_frames_reach_recorder_but_oversized_remain_fatal() {
        assert_eq!(usable_frame_length(100, 128, 0x40).unwrap(), Some(100));
        assert_eq!(usable_frame_length(0, 128, 0).unwrap(), Some(0));
        assert_eq!(usable_frame_length(100, 128, 0).unwrap(), Some(100));
        for flags in [0, 0x40] {
            assert_eq!(
                usable_frame_length(129, 128, flags).unwrap_err().kind(),
                io::ErrorKind::InvalidData
            );
        }
    }
    #[test]
    fn v4l2_structs_match_linux_x86_64_abi() {
        assert_eq!(size_of::<V4l2PixFormat>(), 48);
        assert_eq!(size_of::<V4l2Format>(), 208);
        assert_eq!(offset_of!(V4l2Format, pix), 8);
        assert_eq!(size_of::<V4l2RequestBuffers>(), 20);
        assert_eq!(size_of::<V4l2Buffer>(), 88);
        assert_eq!(offset_of!(V4l2Buffer, memory), 60);
        assert_eq!(offset_of!(V4l2Buffer, m_offset), 64);
        assert_eq!(offset_of!(V4l2Buffer, length), 72);
        assert_eq!(size_of::<V4l2StreamParm>(), 204);
        assert_eq!(offset_of!(V4l2StreamParm, tpf_numerator), 12);
    }
}
