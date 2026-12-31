//! Standalone diagnostic. Host times are monotonic microseconds since the run began,
//! not wall time. Neither the origin nor the relation to frame/IMU clocks is known.
use std::io::{self, Error};

// Host before, host after, device. Keep integer precision until differencing.
type Sample = [u64; 3];

struct Fit {
    offset_us: f64,
    drift_ppm: f64,
    rtt_us: [u64; 3],
}

fn analyze(rows: &[Sample]) -> io::Result<Fit> {
    if rows.len() < 3
        || rows.iter().any(|r| r[1] <= r[0])
        || rows
            .windows(2)
            .any(|p| p[1][0] < p[0][1] || p[1][2] <= p[0][2])
    {
        return Err(Error::other(
            "need >=3 ordered, non-overlapping positive RTTs and an advancing clock",
        ));
    }
    let midpoint2 = |r: &Sample| i128::from(r[0]) + i128::from(r[1]);
    let origin = midpoint2(&rows[0]);
    let offset2 = i128::from(rows[0][2]) * 2 - origin;
    // Least squares of device-minus-host against elapsed host midpoint.
    let mut rtt = Vec::new();
    let mut x_mean = 0.;
    let mut y_mean = 0.;
    let mut xx = 0.;
    let mut xy = 0.;
    for (i, row) in rows.iter().enumerate() {
        rtt.push(row[1] - row[0]);
        let x = (midpoint2(row) - origin) as f64 / 2.;
        let y = (2 * i128::from(row[2]) - midpoint2(row) - offset2) as f64 / 2.;
        let dx = x - x_mean;
        x_mean += dx / (i + 1) as f64;
        y_mean += (y - y_mean) / (i + 1) as f64;
        xx += dx * (x - x_mean);
        xy += dx * (y - y_mean);
    }
    let slope = xy / xx;
    rtt.sort_unstable();
    let n = rtt.len();
    Ok(Fit {
        offset_us: offset2 as f64 / 2. + y_mean - slope * x_mean,
        drift_ppm: slope * 1e6,
        rtt_us: [rtt[0], rtt[(n - 1) / 2].midpoint(rtt[n / 2]), rtt[n - 1]],
    })
}

use scan_driver::{
    RAPTOR_PID, RAPTOR_VID,
    orbbec_xu::*,
    usb::{UsbDeviceInfo, enumerate_usb_devices},
    xu::XuHandle,
};
use std::{
    fs,
    io::BufRead,
    os::{
        fd::AsRawFd,
        unix::fs::{FileTypeExt, MetadataExt},
    },
    path::Path,
    thread,
    time::{Duration, Instant},
};

fn decode(raw: &[u8]) -> io::Result<u64> {
    if raw.len() != 18 {
        return Err(Error::other("expected 18 bytes from get_struct(1037)"));
    }
    Ok(u64::from_le_bytes(raw[..8].try_into().unwrap()))
}

fn parse(line: &str) -> io::Result<Sample> {
    let mut fields = line.split(',');
    let mut row = [0; 3];
    for value in &mut row {
        *value = fields
            .next()
            .and_then(|s| s.parse().ok())
            .ok_or_else(|| Error::other("expected before_us,after_us,device_us"))?;
    }
    if fields.next().is_some() {
        return Err(Error::other("extra CSV field"));
    }
    Ok(row)
}

fn unique<T>(items: impl IntoIterator<Item = T>) -> io::Result<T> {
    let mut it = items.into_iter();
    match (it.next(), it.next()) {
        (Some(item), None) => Ok(item),
        _ => Err(Error::other(
            "require exactly one Raptor and one interface-0 capture node",
        )),
    }
}

fn firmware(version: &[u8]) -> io::Result<()> {
    if !version.starts_with(b"1.5.9\0") {
        return Err(Error::other("require Raptor FW 1.5.9"));
    }
    Ok(())
}

fn discover() -> io::Result<UsbDeviceInfo> {
    unique(
        enumerate_usb_devices()?
            .into_iter()
            .filter(|d| (d.vid, d.pid) == (RAPTOR_VID, RAPTOR_PID)),
    )
}

fn char_number(meta: fs::Metadata) -> io::Result<u64> {
    if !meta.file_type().is_char_device() {
        return Err(Error::other("not a character device"));
    }
    Ok(meta.rdev())
}

// Include metadata nodes, HID and raw USB. Require a host-wide /proc view;
// refuse inaccessible fd tables rather than assuming an idle scanner.
fn check_users(numbers: &[u64]) -> io::Result<()> {
    for process in fs::read_dir("/proc")? {
        let process = process?;
        let Ok(pid) = process.file_name().to_string_lossy().parse::<u32>() else {
            continue;
        };
        if pid == std::process::id() {
            continue;
        }
        let fds = match fs::read_dir(process.path().join("fd")) {
            Err(e) if e.kind() == io::ErrorKind::NotFound => continue,
            result => result?,
        };
        for fd in fds {
            match fs::metadata(fd?.path()) {
                Ok(m) if m.file_type().is_char_device() && numbers.contains(&m.rdev()) => {
                    return Err(Error::other(format!("Raptor busy (pid {pid})")));
                }
                Err(e) if e.kind() != io::ErrorKind::NotFound => return Err(e),
                _ => (),
            }
        }
    }
    Ok(())
}

fn require_idle(mut get: impl FnMut(u32) -> io::Result<i32>) -> io::Result<()> {
    for id in [
        PROP_EMITTER_ENABLE,
        PROP_LASER_STROBE,
        PROP_LASER_ENABLE_V14,
        PROP_BLUE_LASER_MODE,
        PROP_IR_LED_ENABLE,
        PROP_BUTTON_LED,
        PROP_AUX_ENABLE,
    ] {
        if get(id)? != 0 {
            return Err(Error::other("illumination not idle"));
        }
    }
    Ok(())
}

fn capture() -> io::Result<Vec<Sample>> {
    let device = discover()?;
    let ir = unique(device.video_nodes.iter().filter(|v| v.interface_num == 0))?;
    let usb = device.sysfs_dir.canonicalize()?;
    let mut numbers = vec![char_number(fs::metadata(format!(
        "/dev/bus/usb/{:03}/{:03}",
        device.bus_num, device.dev_num
    ))?)?];
    for class in ["/sys/class/video4linux", "/sys/class/hidraw"] {
        for entry in fs::read_dir(class)? {
            let entry = entry?;
            if entry.path().canonicalize()?.starts_with(&usb) {
                numbers.push(char_number(fs::metadata(
                    Path::new("/dev").join(entry.file_name()),
                )?)?);
            }
        }
    }
    check_users(&numbers)?;
    // Pin the verified character device so a reused path cannot redirect the XU open.
    let pin = fs::File::open(&ir.dev_path)?;
    let number = char_number(pin.metadata()?)?;
    let node = Path::new("/sys/class/video4linux")
        .join(ir.dev_path.file_name().unwrap())
        .canonicalize()?;
    // Linux dev_t encoding (as in XuHandle::device_number).
    let major = ((number >> 8) & 0xfff) | ((number >> 32) & 0xffff_f000);
    let minor = (number & 0xff) | ((number >> 12) & 0xffff_ff00);
    if !node.starts_with(&usb)
        || !numbers.contains(&number)
        || Path::new("/sys/dev/char")
            .join(format!("{major}:{minor}"))
            .canonicalize()?
            != node
        || char_number(fs::metadata(&ir.dev_path)?)? != number
        || discover()? != device
    {
        return Err(Error::other("Raptor changed"));
    }
    let xu = XuHandle::open(Path::new(&format!("/proc/self/fd/{}", pin.as_raw_fd())))?;
    let client = OrbbecXuClient::new(&xu);
    check_users(&numbers)?;
    firmware(&client.get_struct(PROP_VERSION_INFO)?)?;
    let mut rows = Vec::new();
    let start = Instant::now();
    for i in 0..31 {
        if i != 0 {
            thread::sleep(Duration::from_secs(1));
        }
        check_users(&numbers)?;
        if discover()? != device {
            return Err(Error::other("Raptor changed"));
        }
        require_idle(|id| client.get_int(id))?;
        let before = start.elapsed().as_micros() as u64;
        let raw = client.get_struct(1037)?;
        let after = start.elapsed().as_micros() as u64;
        let device_us = decode(&raw)?;
        println!("{before},{after},{device_us}");
        rows.push([before, after, device_us]);
    }
    Ok(rows)
}

const USAGE: &str = "cargo run -p scan-driver --example raptor_clock -- --capture > samples.csv
  Linux host only: close scanner apps, require full /proc visibility. 31 idle samples ~1s apart.
  Ownership checks are snapshots, not an exclusive lock. Do not start other clients.
cargo run -p scan-driver --example raptor_clock -- --offline < samples.csv
  CSV without header: host_before_us,host_after_us,device_us";

fn main() -> io::Result<()> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let rows = match args.as_slice() {
        [mode] if mode == "--capture" => capture()?,
        [mode] if mode == "--offline" => io::stdin()
            .lock()
            .lines()
            .map(|line| parse(&line?))
            .collect::<io::Result<Vec<_>>>()?,
        [mode] if mode == "--help" => {
            println!("{USAGE}");
            return Ok(());
        }
        _ => return Err(Error::other(USAGE)),
    };
    let fit = analyze(&rows)?;
    eprintln!(
        "n={} RTT_us[min,median,max]={:?} fitted_device_minus_host_at_first_midpoint_us={:.2} drift_ppm={:+.3}",
        rows.len(),
        fit.rtt_us,
        fit.offset_us,
        fit.drift_ppm
    );
    eprintln!(
        "Midpoint estimates only; asymmetric latency and retries can bias offset and drift. No frame clock mapping implied."
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reject_busy_before_clock_read() {
        let mut calls = 0;
        let result = require_idle(|_| {
            calls += 1;
            Ok(1)
        });
        assert!(result.is_err());
        assert_eq!(calls, 1);
        assert!(require_idle(|_| Err(Error::other("unknown"))).is_err());
        assert!(require_idle(|_| Ok(0)).is_ok());
    }

    #[test]
    fn reject_invalid_runs() {
        let rows = [[0, 2, 1], [3, 5, 4], [6, 8, 7]];
        assert!(analyze(&rows[..2]).is_err());
        for last in [[6, 5, 7], [6, 6, 7], [4, 8, 7], [6, 8, 4], [6, 8, 1]] {
            assert!(analyze(&[rows[0], rows[1], last]).is_err());
        }
    }

    #[test]
    fn exact_reader_shape_and_little_endian_only() {
        let mut bytes = [255; 19];
        bytes[..8].copy_from_slice(&4560641241_u64.to_le_bytes());
        assert_eq!(decode(&bytes[..18]).unwrap(), 4560641241);
        assert!(decode(&bytes[..17]).is_err());
        assert!(decode(&bytes).is_err());
    }

    #[test]
    fn strict_offline_rows() {
        assert_eq!(parse("0,10,5").unwrap(), [0, 10, 5]);
        for row in ["1,2", "1,2,3,4", "1,-2,3", "", "x,2,3"] {
            assert!(parse(row).is_err());
        }
    }

    #[test]
    fn no_ambiguous_selection_or_firmware_prefix_match() {
        assert!(unique([1, 2]).is_err());
        assert!(unique(Vec::<u8>::new()).is_err());
        assert_eq!(unique([7]).unwrap(), 7);
        assert!(firmware(b"1.5.9\0more").is_ok());
        assert!(firmware(b"1.5.90\0").is_err());
        assert!(firmware(b"1.5.7\0").is_err());
    }

    #[test]
    fn midpoint_fit_preserves_signed_offset_and_ppm() {
        let fit = analyze(&[
            [99, 101, 50],
            [1_000_097, 1_000_103, 1_000_060],
            [2_000_098, 2_000_102, 2_000_070],
        ])
        .unwrap();
        assert_eq!(fit.offset_us, -50.0);
        assert!((fit.drift_ppm - 10.0).abs() < 1e-8);
        assert_eq!(fit.rtt_us, [2, 4, 6]);
    }
}
