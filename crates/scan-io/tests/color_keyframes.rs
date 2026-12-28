use scan_io::project::{ColorKeyframe, ColorPixels, ProjectCaptureMetadata, RaptorProject};

fn frame() -> ColorKeyframe {
    ColorKeyframe {
        source_id: [7; 32],
        frame_id: 17,
        host_timestamp_us: 1200,
        exposure_start_us: Some(1100),
        exposure_us: Some(80),
        white_pulse_us: Some(60),
        calibration_sha256: Some([9; 32]),
        camera_to_source: Some([0., 0., 0., 1., 8., -3., 25.]),
        color_confidence: Some(0.75),
        width: 2,
        height: 1,
        pixels: ColorPixels::Rgb8(vec![0, 0, 0, 255, 200, 8].into()),
    }
}

#[test]
fn color_survives_without_inventing_sync_or_altering_geometry() {
    let project = RaptorProject::default();
    let mut second = frame();
    second.source_id = [8; 32]; // same local frame number, independent capture
    second.exposure_start_us = None;
    second.camera_to_source = None;
    second.color_confidence = None;
    second.pixels = ColorPixels::Yuyv422(vec![16, 128, 235, 128].into());
    let mut meta = ProjectCaptureMetadata {
        color_keyframes: vec![frame(), second],
        ..Default::default()
    };
    for cylinders in [vec![], vec![1, 2, 3]] {
        meta.cylinders = cylinders;
        let mut bytes = vec![];
        project.save_with_metadata(&mut bytes, &meta).unwrap();
        let (geometry, loaded) = RaptorProject::load_with_metadata(&bytes[..]).unwrap();
        assert_eq!(geometry, project);
        assert_eq!(loaded, meta);
        let start = bytes.windows(8).position(|w| w == b"RAPTRGB1").unwrap();
        for end in start..bytes.len() {
            assert!(RaptorProject::load_with_metadata(&bytes[..end]).is_err());
        }
        let mut extra = bytes.clone();
        extra.push(0);
        assert!(RaptorProject::load_with_metadata(&extra[..]).is_err());
        let pixel = bytes
            .windows(6)
            .position(|w| w == [0, 0, 0, 255, 200, 8])
            .unwrap();
        bytes[pixel] ^= 1;
        assert!(RaptorProject::load_with_metadata(&bytes[..]).is_err());
    }
}

#[test]
fn reject_invalid_color_before_writing_project() {
    let reject = |frames| {
        let meta = ProjectCaptureMetadata {
            color_keyframes: frames,
            ..Default::default()
        };
        let mut out = vec![];
        assert!(
            RaptorProject::default()
                .save_with_metadata(&mut out, &meta)
                .is_err()
        );
        assert!(out.is_empty());
    };
    reject(vec![frame(), frame()]);
    for bad in [
        ColorKeyframe {
            width: u32::MAX,
            height: u32::MAX,
            ..frame()
        },
        ColorKeyframe {
            width: 1,
            pixels: ColorPixels::Yuyv422(vec![0, 0].into()),
            ..frame()
        },
        ColorKeyframe {
            height: 0,
            ..frame()
        },
        ColorKeyframe {
            width: 3,
            ..frame()
        },
        ColorKeyframe {
            camera_to_source: Some([0.; 7]),
            ..frame()
        },
        ColorKeyframe {
            camera_to_source: Some([f32::NAN; 7]),
            ..frame()
        },
        ColorKeyframe {
            color_confidence: Some(f32::NAN),
            ..frame()
        },
        ColorKeyframe {
            color_confidence: Some(1.1),
            ..frame()
        },
        ColorKeyframe {
            white_pulse_us: Some(0),
            ..frame()
        },
        ColorKeyframe {
            source_id: [0; 32],
            ..frame()
        },
    ] {
        reject(vec![bad]);
    }
}
