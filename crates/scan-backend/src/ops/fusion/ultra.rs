//! Opt-in uniform V2 replay. This changes admissibility, not sensor accuracy.
use super::{
    AppStateSnapshot, AtomicBool, HashSet, Pose3, ReplayRegion, Request, TsdfVolume, check, cross,
    dot, sub,
};
use crate::timeline::Frame;
use scan_api::memory::MemoryReading;
use scan_slam::tsdf::CHUNK_SIZE;

const MIB: usize = 1 << 20;
const LIMIT: &str =
    "Ultra: RAM-Budget überschritten. Gröberes Raster oder kleineren Ausschnitt wählen.";
const UNKNOWN: &str = "Ultra: verfügbarer RAM oder Prozesslimit unbekannt";

fn memory() -> Result<(MemoryReading, u64), String> {
    let reading = MemoryReading::read().ok_or(UNKNOWN)?;
    // MemoryReading includes parent cgroups. A finite address space limit can
    // be tighter still, especially with mapped project and GPU buffers.
    let mut available = reading
        .available_mib
        .checked_mul(MIB as u64)
        .ok_or(UNKNOWN)?;
    let limits = std::fs::read_to_string("/proc/self/limits").map_err(|_| UNKNOWN)?;
    let limit = limits
        .lines()
        .find_map(|s| s.strip_prefix("Max address space"))
        .and_then(|s| s.split_whitespace().next())
        .ok_or(UNKNOWN)?;
    if limit != "unlimited" {
        let status = std::fs::read_to_string("/proc/self/status").map_err(|_| UNKNOWN)?;
        let used = status
            .lines()
            .find_map(|s| s.strip_prefix("VmSize:"))
            .and_then(|s| s.split_whitespace().next()?.parse::<u64>().ok())
            .and_then(|n| n.checked_mul(1024))
            .ok_or(UNKNOWN)?;
        available = available.min(
            limit
                .parse::<u64>()
                .map_err(|_| UNKNOWN)?
                .saturating_sub(used),
        );
    }
    Ok((reading, available))
}

pub(super) struct Plan {
    pub budget: usize,
    pub history: serde_json::Value,
    baseline_mib: u64,
    max_chunks_bytes: usize,
    fixed: usize,
}

#[cfg(test)]
#[test]
fn ultra_sparse_mesh_budget_accounts_for_cells_not_padded_blocks() {
    assert!(mesh_fits(1024, 1024, 1, 4096));
    assert!(!mesh_fits(1024, 1024, 2, 4096));
    assert!(!mesh_fits(0, usize::MAX, usize::MAX, usize::MAX));
}

fn mesh_fits(fixed: usize, chunks: usize, cells: usize, budget: usize) -> bool {
    fixed as u128 + 2 * chunks as u128 + 1024 * cells as u128 <= budget as u128
}

impl Plan {
    pub fn check_mesh(
        &self,
        volume: &TsdfVolume,
        opts: &scan_slam::tsdf::ExtractOptions<'_>,
        stop: &AtomicBool,
    ) -> Result<(), String> {
        let fits = |n| mesh_fits(self.fixed, volume.chunk_bytes(), n, self.budget);
        if !fits(volume.voxel_count()) {
            let cells = volume.mesh_cell_count(opts, || check(stop).is_err());
            check(stop)?;
            if !cells.is_some_and(fits) {
                return Err(LIMIT.into());
            }
        }
        self.monitor(volume.chunk_bytes())
    }
    pub fn monitor(&self, bytes: usize) -> Result<(), String> {
        let reading = MemoryReading::read().ok_or(UNKNOWN)?;
        if bytes > self.max_chunks_bytes
            || reading.available_mib == 0
            || reading.rss_mib.saturating_sub(self.baseline_mib) > (self.budget / MIB) as u64
        {
            return Err(LIMIT.into());
        }
        Ok(())
    }
}

// Always use the uncut, unoptimised active branch, never live preview bounds.
pub(super) fn extent(path: &[(usize, &Frame)], stop: &AtomicBool) -> Result<u64, String> {
    if path.len() < 2 {
        return Err("Ultra benötigt mindestens zwei Laser+ Messframes".into());
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for &(_, frame) in path {
        check(stop)?;
        let laser = frame.laser.as_ref().filter(|l| l.valid(frame.points.len()))
            .ok_or("Ultra benötigt Laser+ Daten in jedem Frame; NIR und ältere Aufnahmen ohne Linienzuordnung werden nicht unterstützt")?;
        let p = laser.pose;
        let axes: [[f64; 3]; 3] = std::array::from_fn(|i| [p[3 * i], p[3 * i + 1], p[3 * i + 2]]);
        if (dot(cross(axes[0], axes[1]), axes[2]) - 1.).abs() > 1e-4
            || (0..3)
                .any(|i| (0..3).any(|j| (dot(axes[i], axes[j]) - f64::from(i == j)).abs() > 1e-4))
        {
            return Err("Ultra: ungültige Laser-Pose".into());
        }
        if frame.points.is_empty() || frame.points.len() != frame.rays.len() {
            return Err("Ultra: unvollständiger Messframe".into());
        }
        for (i, (&point, &ray)) in frame.points.iter().zip(&frame.rays).enumerate() {
            if i % 4096 == 0 {
                check(stop)?;
            }
            if !(0.99..=1.01).contains(&dot(ray, ray)) || !point.iter().all(|v| v.is_finite()) {
                return Err("Ultra: ungültiger Messpunkt oder Sehstrahl".into());
            }
            for k in 0..3 {
                lo[k] = lo[k].min(point[k]);
                hi[k] = hi[k].max(point[k]);
            }
        }
    }
    let length = sub(hi, lo).into_iter().fold(0., f64::max);
    if !length.is_finite() || length <= 0. {
        return Err("Ultra: ungültige Originalgröße".into());
    }
    Ok((length * 1000.).ceil() as u64)
}

pub(super) fn plan(
    a: &AppStateSnapshot,
    r: Request,
    length_um: u64,
    path: &[(usize, &Frame)],
    poses: &[Pose3],
    region: Option<&ReplayRegion>,
    local: bool,
    stop: &AtomicBool,
) -> Result<Plan, String> {
    let v = r.v2.ok_or("Ultra benötigt Fusion V2")?;
    let (reading, available) = memory()?;
    let minimum = scan_api::ultra_minimum_um(length_um, available)
        .ok_or("Ultra benötigt mehr als 8 GB verfügbaren RAM")?;
    if r.voxel < minimum as f32 / 1000. {
        return Err(format!(
            "Ultra: mindestens {minimum} µm bei {length_um} µm Originalgröße und {:.3} GB verfügbarem RAM",
            available as f64 / 1e9
        ));
    }
    let d = &a.device;
    let manual = (!d.fusion_ram_auto).then_some(d.fusion_ram_mb);
    let budget =
        (u64::from(reading.budget(manual, d.reserve_pct)) * MIB as u64).min(available / 10 * 7);
    let budget = usize::try_from(budget).map_err(|_| LIMIT)?;
    let mut probe = TsdfVolume::new(r.voxel);
    probe.integrate_samples(&[[0.; 4]]);
    let chunk = probe.chunk_bytes();
    // Existing input/Undo remain resident and are already charged to available
    // RAM. Reserve additional frame history, normal/mask and per-frame buffers,
    // dry index, balanced splats, dual mesh, welding and publication scratch.
    let samples: u128 = path.iter().map(|(_, f)| f.points.len() as u128).sum();
    let fixed = 128 * MIB as u128 + path.len() as u128 * 4096 + samples * 260;
    // Local volumes leave before mesh extraction, so retain their full reserve.
    // Whole replay checks the actual dual-cell work just before extraction.
    let per_block = if local {
        chunk as u128 + 128 + (CHUNK_SIZE as u128).pow(3) * 1024
    } else {
        2 * chunk as u128 + 128
    };
    if fixed > budget as u128 {
        return Err(LIMIT.into());
    }
    let max_blocks = (budget as u128 - fixed) / per_block;
    let inv = 1. / f64::from(r.voxel);
    let pad = (f64::from(r.band).hypot(f64::from(v.radius_mm)) * inv).ceil() as i32 + 1;
    let mut blocks = HashSet::new();
    for (&(_, f), delta) in path.iter().zip(poses) {
        check(stop)?;
        for (i, &point) in f.points.iter().enumerate() {
            if i % 4096 == 0 {
                check(stop)?;
            }
            let q = delta.transform_point(point);
            if !q.iter().all(|x| (x * inv).abs() < 1e9) {
                return Err("Ultra: ungültige Rasterkoordinate".into());
            }
            if region.is_some_and(|m| !m.contains(q)) {
                continue;
            }
            let [xs, ys, zs] = q.map(|x| {
                let c = (x * inv).floor() as i32;
                (c - pad).div_euclid(CHUNK_SIZE)..=(c + pad).div_euclid(CHUNK_SIZE)
            });
            for x in xs {
                for y in ys.clone() {
                    for z in zs.clone() {
                        if blocks.insert([x, y, z]) && blocks.len() as u128 > max_blocks {
                            return Err(LIMIT.into());
                        }
                    }
                }
            }
        }
    }
    let plan_bytes = (fixed + blocks.len() as u128 * per_block) as usize;
    Ok(Plan {
        budget,
        baseline_mib: reading.rss_mib,
        fixed: fixed as usize,
        max_chunks_bytes: blocks.len().checked_mul(chunk).ok_or(LIMIT)?,
        history: serde_json::json!({"policy":2,"mesh_check_separate":!local,"length_um":length_um,"minimum_um":minimum,
            "available_bytes":available,"available_gb":available as f64 / 1e9,"budget_bytes":budget,
            "dry_blocks":blocks.len(),"chunk_bytes":chunk,"plan_bytes":plan_bytes,"effective_mm":r.voxel}),
    })
}
