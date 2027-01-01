//! Offline check for the paired Gen 1 firmware 1.5.9 flash snapshot.
//! Synthetic pixel sensitivity, not a physical accuracy measurement.
use scan_cal::geometry::project_point;
use scan_cal::orbbec_flash::parse_laser_flash_blob;
use scan_cal::triangulate::triangulate_laser_pixel;

#[test]
#[ignore = "requires ODS_RAPTOR_PROFILE_PAIR (two adjacent 8 KiB blocks)"]
fn raptor_profile_pair() {
    let bytes = std::fs::read(std::env::var_os("ODS_RAPTOR_PROFILE_PAIR").unwrap()).unwrap();
    assert_eq!(bytes.len(), 16384);
    let (a, b) = bytes.split_at(8192);
    let left = parse_laser_flash_blob(a).unwrap();
    let right = parse_laser_flash_blob(b).unwrap();
    for (block, profiles) in [(a, &left), (b, &right)] {
        assert_eq!(profiles.len(), 4);
        for (i, profile) in profiles.iter().enumerate() {
            let record = &block[60 + i * 1680..][..1680];
            let mode = if record[16..].starts_with(b"CROSS_LAS_L_SCAN") {
                "CROSS_LAS_L_SCAN"
            } else {
                assert!(record[16..].starts_with(b"LAS_L_SCAN"));
                "LAS_L_SCAN"
            };
            let k = profile.ir1_intrinsics;
            println!("{i}: {mode} {}x{} cx={:.4}", k.width, k.height, k.cx);
            assert_eq!(profile.laser_planes.len(), 7);
            assert_eq!(profile.laser_planes, profiles[0].laser_planes);
            for sheet in record[296..576].chunks_exact(40) {
                assert!(sheet[16..].iter().all(|&b| b == 0));
            }
        }
    }
    assert_eq!(left[0], left[2]);
    assert_eq!(left[1], left[3]);
    let (a, b) = (&left[0], &right[0]);
    for cal in [a, b] {
        let k = cal.ir1_intrinsics;
        assert_eq!((k.width, k.height), (1920, 1200));
    }
    for z in [200., 300., 400.] {
        for y in [-50., 0., 50.] {
            let mut offsets = Vec::new();
            for (p, q) in a.laser_planes.iter().zip(&b.laser_planes) {
                assert_eq!(p.index, q.index);
                let x = -(p.cy2 * y * y + p.b * y + p.c * z + p.d) / p.a;
                let (u, v) = project_point([x, y, z], &a.ir1_intrinsics, &a.ir1_distortion).unwrap();
                assert!((0.0..1920.).contains(&u) && (0.0..1200.).contains(&v));
                let pa = triangulate_laser_pixel(u, v, &a.ir1_intrinsics, &a.ir1_distortion, p).unwrap();
                let pb = triangulate_laser_pixel(u, v, &b.ir1_intrinsics, &b.ir1_distortion, q).unwrap();
                assert!((pa[2] - z).abs() < 0.0001);
                offsets.push(pb[2] - pa[2]);
            }
            println!("z={z} y={y} B-A depth mm {offsets:.5?}");
        }
    }
}
