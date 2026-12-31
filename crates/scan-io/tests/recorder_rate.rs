//! Opt-in wall-clock test; no camera access. The input is never opened for writing.
use scan_io::raw_recording::{RawReader, RawRecorder, RawWriter, StreamKind};
use std::io::{self, BufReader, Write};
use std::time::{Duration, Instant};

// Unlike io::sink(), keep the CRC trailer observable in optimized builds.
struct Discard;
impl Write for Discard {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        Ok(std::hint::black_box(bytes).len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[test]
#[ignore = "set SCAN_BLUE_RAW to a Raptor capture; run on an idle host"]
fn recorder_keeps_up_with_50hz_stereo() -> io::Result<()> {
    // Even a truncated archive can supply the two representative payloads.
    let file = std::fs::File::open(std::env::var_os("SCAN_BLUE_RAW").unwrap())?;
    let mut reader = RawReader::open(BufReader::new(file))?;
    let mut samples = [None, None];
    while let Some(record) = reader.next_record()? {
        let index = match record.kind {
            StreamKind::Ir1 => 0,
            StreamKind::Ir2 => 1,
            _ => continue,
        };
        samples[index].get_or_insert(record);
        if samples.iter().all(Option::is_some) {
            break;
        }
    }
    let frames = samples.map(|s| s.expect("need both IR streams"));
    let bytes = frames.iter().map(|f| f.payload.len()).sum::<usize>();
    let start = Instant::now();
    let mut writer = RawWriter::create(Discard)?;
    for _ in 0..20 {
        for frame in &frames {
            writer.write_record(frame)?;
        }
    }
    eprintln!(
        "{bytes} bytes/pair, sink write: {:?}/pair",
        start.elapsed() / 20
    );
    let path = std::env::temp_dir().join(format!("stereo-{}.raptor-raw", std::process::id()));
    for disk in [false, true] {
        let recorder = if disk {
            RawRecorder::create(&path)?
        } else {
            RawRecorder::with_writer(Discard, 32)?
        };
        let sink = recorder.sink();
        let start = Instant::now();
        let submitted = (0..100).try_for_each(|i| {
            std::thread::sleep(Duration::from_millis(i * 20).saturating_sub(start.elapsed()));
            for frame in &frames {
                sink.submit(frame.clone())?;
            }
            Ok::<_, io::Error>(())
        });
        drop(sink);
        let result = recorder.finish();
        eprintln!(
            "disk={disk} elapsed={:?} result={result:?}",
            start.elapsed()
        );
        if disk {
            let file = std::fs::File::open(&path)?;
            std::fs::remove_file(&path)?;
            submitted?;
            result?;
            let mut reader = RawReader::open(BufReader::new(file))?;
            for _ in 0..100 {
                for frame in &frames {
                    assert!(reader.next_record()?.as_ref() == Some(frame));
                }
            }
            assert_eq!(
                reader.next_record()?.unwrap().kind,
                StreamKind::RecordingEnd
            );
            assert!(reader.next_record()?.is_none());
        } else {
            submitted?;
            result?;
        }
    }
    Ok(())
}
