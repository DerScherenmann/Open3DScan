use scan_io::derived::*;
use std::io::Cursor;

#[test]
fn reads_v1_with_mandatory_arrays_without_inventing_laser_metadata() {
    let mut bytes = b"RAPTDERV".to_vec();
    for word in [1u32, 1, 7, 0, 42] {
        bytes.extend(word.to_le_bytes());
    }
    bytes.extend([1, 0, b's']);
    let mut payload = vec![0u8; 64];
    payload.extend(1u32.to_le_bytes());
    for value in [1f32, 2., 3., 0.07, 0., 0., -1.] {
        payload.extend(value.to_le_bytes());
    }
    bytes.push(1);
    bytes.extend((payload.len() as u32).to_le_bytes());
    bytes.extend(&payload);
    bytes.extend(crc32(&payload).to_le_bytes());
    let mut reader = DerivedReader::open(&bytes[..]).unwrap();
    let (DerivedRecord::Frame(f), laser) = reader.next_observed().unwrap().unwrap();
    assert!(laser.is_none());
    assert_eq!(f.sigmas_mm, [0.07]);
    assert_eq!(f.normals, [[0., 0., -1.]]);
    assert!(reader.next_record().unwrap().is_none());
}

#[test]
fn sigma_storage_distinguishes_invalid_from_unknown_and_legacy() {
    let raw = RawReference {
        name: "s".into(),
        size_bytes: 3,
        crc32: 7,
    };
    let mut buffer = Cursor::new(Vec::new());
    let mut writer = DerivedWriter::create(&mut buffer, &raw).unwrap();
    let frame = |sigma| {
        DerivedRecord::Frame(FrameDerived {
            frame_seq: 0,
            timestamp_us: 0,
            pose: [0.; 12],
            tracking_quality: 0.,
            points: vec![[1.; 3]],
            sigmas_mm: vec![sigma],
            normals: vec![],
        })
    };
    for bad in [f32::NAN, -0.01, f32::INFINITY] {
        assert_eq!(
            writer.write_record(&frame(bad)).unwrap_err().kind(),
            std::io::ErrorKind::InvalidInput
        );
    }
    writer.write_record(&frame(0.)).unwrap();
    writer.finish().unwrap();
    let mut data = buffer.into_inner();
    data[8..12].copy_from_slice(&2u32.to_le_bytes());
    assert_eq!(
        DerivedReader::open(&data[..])
            .unwrap()
            .next_observed()
            .unwrap(),
        Some((frame(0.), None))
    );
    let n = data.len();
    data[n - 8..n - 4].copy_from_slice(&(-1f32).to_le_bytes());
    let checksum = crc32(&data[36..n - 4]);
    data[n - 4..].copy_from_slice(&checksum.to_le_bytes());
    let error = DerivedReader::open(&data[..])
        .unwrap()
        .next_record()
        .unwrap_err();
    assert!(error.to_string().contains("sigma"));
}

#[test]
fn laser_identity_is_in_the_same_crc_as_geometry() {
    let raw = RawReference {
        name: "scan".into(),
        size_bytes: 12,
        crc32: 123,
    };
    let frame = DerivedRecord::Frame(FrameDerived {
        frame_seq: 42,
        timestamp_us: 321,
        pose: [0.; 12],
        tracking_quality: 0.,
        points: vec![[1., 2., 3.], [4., 5., 6.]],
        sigmas_mm: vec![],
        normals: vec![],
    });
    let mut laser = LaserEvidence {
        calibration_sha256: [9; 32],
        ir2_seq: 23,
        ir2_timestamp_us: 320,
        registration: Registration::Unavailable,
        samples: vec![
            LaserSample {
                plane_index: 6,
                row: 45,
                match_error_px: 0.25,
            },
            LaserSample {
                plane_index: 0,
                row: 44,
                match_error_px: 0.125,
            },
        ],
    };
    let mut bytes = Cursor::new(Vec::new());
    let mut writer = DerivedWriter::create(&mut bytes, &raw).unwrap();
    writer.write_observed(&frame, Some(&laser)).unwrap();
    let last = laser.samples.pop().unwrap();
    assert!(writer.write_observed(&frame, Some(&laser)).is_err());
    laser.samples.push(last);
    writer.finish().unwrap();
    let mut data = bytes.into_inner();
    let mut reader = DerivedReader::open(&data[..]).unwrap();
    assert_eq!(reader.next_observed().unwrap(), Some((frame, Some(laser))));
    assert!(reader.next_observed().unwrap().is_none());
    let pos = data.len() - 5;
    data[pos] ^= 1;
    assert!(
        DerivedReader::open(&data[..])
            .unwrap()
            .next_record()
            .unwrap_err()
            .to_string()
            .contains("CRC")
    );
}
