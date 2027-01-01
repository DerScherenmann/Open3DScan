//! Offline wire fixtures exercising the production raw container and decoders.
//! Including the std-only container avoids a driver -> scan-io runtime dependency.
// Resolve child modules as in scan-io (a path on the .rs file changes their base).
#[allow(dead_code)]
#[path = "../../scan-io/src"]
pub mod io_source {
    pub mod raw_recording;
}
use io_source::raw_recording;

use raw_recording::{CaptureTiming, RawReader, RawRecord, RawWriter, StreamKind};
use scan_driver::transport::{hid::ImuSample, rle::decode_mjpg_gray, texture::yuyv_to_rgb8};

#[test]
fn original_rle_jpeg_yuyv_and_ten_sample_hid_roundtrip_without_transcoding() {
    let mut hid = vec![0; 248];
    hid[..4].copy_from_slice(&[1, 7, 24, 10]);
    for index in 0..10 {
        let offset = 8 + index * 24;
        hid[offset..offset + 2].copy_from_slice(&(index as u16).to_le_bytes());
        hid[offset + 6..offset + 8].copy_from_slice(&8192i16.to_le_bytes());
        hid[offset + 16..offset + 24]
            .copy_from_slice(&(1_000_000 + index as u64 * 5_000).to_le_bytes());
    }
    let payloads = [
        (
            StreamKind::Ir1,
            u32::from_le_bytes(*b"MJPG"),
            vec![70, 255, 70, 225, 0, 0],
        ),
        (
            StreamKind::Ir2,
            u32::from_le_bytes(*b"MJPG"),
            include_bytes!("data/gray.jpg").to_vec(),
        ),
        (
            StreamKind::Rgb,
            u32::from_le_bytes(*b"YUYV"),
            [80, 128, 80, 128].repeat(64),
        ),
        (StreamKind::Imu, u32::from_le_bytes(*b"HID1"), hid.clone()),
        // Unknown/undecodable HID reports must survive too, including buttons.
        (
            StreamKind::Imu,
            u32::from_le_bytes(*b"HID1"),
            vec![2, 0, 16, 1, 0, 0, 0, 0],
        ),
    ];
    let mut bytes = Vec::new();
    let mut expected = Vec::new();
    {
        let mut writer = RawWriter::create(&mut bytes).unwrap();
        for (index, (kind, fourcc, payload)) in payloads.into_iter().enumerate() {
            let camera = kind != StreamKind::Imu;
            let record = RawRecord {
                kind,
                width: if camera { 16 } else { 0 },
                height: if camera { 8 } else { 0 },
                fourcc,
                sequence: index as u32,
                timestamp_us: 2_000_000 + index as i64 * 1_000,
                payload,
            };
            writer.write_record(&record).unwrap();
            expected.push(record);
            if camera {
                let timing = CaptureTiming {
                    stream: kind,
                    sequence: index as u32,
                    host_receipt_us: 2_000_100 + index as i64 * 1_000,
                    transport_timestamp_us: 2_000_000 + index as i64 * 1_000,
                    transport_flags: 0x2000,
                    uvc_pts: None,
                    v4l2_pts: None,
                }
                .to_record();
                writer.write_record(&timing).unwrap();
                expected.push(timing);
            }
        }
        writer.write_end_record(3_000_000).unwrap();
    }
    let mut reader = RawReader::open(bytes.as_slice()).unwrap();
    assert!(reader.checksummed());
    let mut replayed = Vec::new();
    while let Some(record) = reader.next_record().unwrap() {
        replayed.push(record);
    }
    assert_eq!(&replayed[..expected.len()], expected);
    assert_eq!(
        decode_mjpg_gray(&replayed[0].payload, 16, 8).unwrap(),
        vec![70; 128]
    );
    assert!(
        decode_mjpg_gray(&replayed[2].payload, 16, 8)
            .unwrap()
            .iter()
            .all(|v| v.abs_diff(70) <= 1)
    );
    assert_eq!(yuyv_to_rgb8(&replayed[4].payload, 16, 8).len(), 16 * 8 * 3);
    assert_eq!(replayed[6].payload, hid);
    let samples = ImuSample::decode_batch(&replayed[6].payload);
    assert_eq!(samples.len(), 10);
    assert_eq!(samples[9].timestamp_us, 1_045_000);
    assert!(ImuSample::decode_batch(&replayed[7].payload).is_empty());
    assert_eq!(replayed.last().unwrap().kind, StreamKind::RecordingEnd);
}
