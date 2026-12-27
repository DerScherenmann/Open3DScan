//! Dump prop_4027 runtime calibration table intrinsics (axis-convention check).
fn main() {
    let dir = std::path::Path::new("captures/calib");
    let table = std::fs::read(dir.join("prop_4027_calib_table.bin")).unwrap();
    let params = std::fs::read(dir.join("prop_4026_baseline.bin")).unwrap();
    let f32_at = |d: &[u8], o: usize| f32::from_le_bytes(d[o..o + 4].try_into().unwrap());
    println!("[4026] mode={} baseline={:.3} focal={:.3} unit={:.3} dispOffset={:.3}",
        u32::from_le_bytes(params[0..4].try_into().unwrap()),
        f32_at(&params, 4), f32_at(&params, 12), f32_at(&params, 16), f32_at(&params, 20));
    let recs = scan_cal::orbbec_flash::parse_prop_4027_table(&table).unwrap();
    println!("[4027] {} records", recs.len());
    for (i, r) in recs.iter().enumerate() {
        let d = &r.depth_intrinsics;
        println!("[4027 #{i}] depth K: {}x{} fx={:.3} fy={:.3} cx={:.3} cy={:.3}",
            d.width, d.height, d.fx, d.fy, d.cx, d.cy);
    }
    // Flash cam cx for comparison.
    let data = std::fs::read(dir.join("flash_0x200000.bin")).unwrap();
    let cals = scan_cal::orbbec_flash::parse_laser_flash_blob(&data).unwrap();
    let c = &cals[2]; // 1920x1200 entry
    println!("[flash 1920] cam1 cx={:.3} cy={:.3} fx={:.3} | cam2 cx={:.3} cy={:.3} fx={:.3}",
        c.ir1_intrinsics.cx, c.ir1_intrinsics.cy, c.ir1_intrinsics.fx,
        c.ir2_intrinsics.cx, c.ir2_intrinsics.cy, c.ir2_intrinsics.fx);
    println!("[mirror check] W-1-cam1.cx={:.3}  W-1-cam2.cx={:.3}",
        1920.0 - 1.0 - c.ir1_intrinsics.cx, 1920.0 - 1.0 - c.ir2_intrinsics.cx);
}
