//! T14: robust, quality-weighted TSDF re-fusion from *measured* uncertainties.
//!
//! Consumes the derived-data side format (T6, `.raptor-derv`) and feeds the
//! per-point σ values into `TsdfVolume::integrate_points_world_weighted` with a
//! robust (Huber) residual weighting — exactly the fusion the research proposal
//! (Stage 1) describes. Two hard rules from the work package:
//!
//! 1. **Unknown uncertainties are never invented.** A frame whose derived data
//!    lacks σ (missing, non-finite, or non-positive) is rejected with an
//!    explicit error; it is NOT silently re-assigned σ_ref.
//! 2. **Adaptive voxel resolution from measured data.** The voxel size is
//!    selected from the measured σ distribution (`select_adaptive_voxel_mm`)
//!    inside the configured bounds — a voxel much finer than ~2σ cannot resolve
//!    anything the measurements actually know.
//!
//! The original σ-median diagnostic selects one uniform size, not spatial
//! adaptation. `fuse_spatial_from_derived` is the opt-in sparse two-level solver.
//! Both require recorded uncertainty; neither changes the live capture defaults.

pub mod laser;

use scan_api::resolution::{AdaptiveRange, ResolutionMode, normalize_voxel_mm};
use scan_io::derived::{DerivedReader, DerivedRecord, FrameDerived, RawReference, crc32_reader};
use scan_slam::{FusionWeighting, TsdfVolume, WeightingMode};

use std::io::{BufReader, Seek};
use std::path::Path;

/// Measured-input statistics of one derived-data fusion run.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DerivedFusionStats {
    pub frames: usize,
    pub points: usize,
    /// Median measured σ (mm).
    pub sigma_median_mm: f32,
    /// 90th percentile measured σ (mm).
    pub sigma_p90_mm: f32,
    /// Selected voxel size (mm) — σ-adaptive within the configured bounds.
    pub voxel_mm: f32,
}

/// Select a voxel size from the measured σ distribution inside `bounds`.
///
/// Principle: a voxel finer than ~2.5× the median σ cannot resolve anything the
/// measurements know; a voxel coarser than the input's effective resolution
/// wastes detail. The bounds from the `ResolutionMode` domain always win.
pub fn select_adaptive_voxel_mm(
    sigma_median_mm: f32,
    bounds: &AdaptiveRange,
) -> scan_api::resolution::NormalizedVoxel {
    let requested = (sigma_median_mm * 2.5)
        .max(bounds.min_mm)
        .min(bounds.max_mm);
    normalize_voxel_mm(requested)
}

/// Result of fusing all frames from a `.raptor-derv` file.
pub struct DerivedFusion {
    pub volume: TsdfVolume,
    pub stats: DerivedFusionStats,
}

/// Fuse every frame of a derived-data file into one TSDF volume.
///
/// `resolution` picks the voxel size: `Fixed { voxel_mm }` uses it verbatim
/// (normalized through the resolution domain); `Adaptive { .. }` selects it
/// from the measured σ distribution inside the configured bounds. The
/// `reference` must match the file's declared raw recording (name, size, CRC)
/// — a mismatch is an error, not a warning.
pub fn fuse_from_derived(
    path: &Path,
    resolution: ResolutionMode,
    reference: &RawReference,
) -> Result<DerivedFusion, String> {
    let mut file =
        BufReader::new(std::fs::File::open(path).map_err(|e| format!("open derived file: {e}"))?);
    let mut reader = DerivedReader::open(&mut file).map_err(|e| e.to_string())?;
    check_reference(&reader.reference, reference)?;

    // First pass: exact diagnostic quantiles, without retaining world-space geometry.
    let mut sigmas = Vec::new();
    let mut previous = None;
    while let Some(DerivedRecord::Frame(f)) = reader
        .next_record()
        .map_err(|e| format!("read derived record: {e}"))?
    {
        check_frame(&f, &mut previous)?;
        sigmas.extend(f.sigmas_mm);
    }
    if sigmas.is_empty() {
        return Err("derived file contains no frames".into());
    }
    let expected_points = sigmas.len();
    sigmas.sort_unstable_by(f32::total_cmp);
    let pick = |q: f64| sigmas[((sigmas.len() - 1) as f64 * q) as usize];
    let (sigma_median, sigma_p90) = (pick(0.5), pick(0.9));
    drop(sigmas);

    let voxel_mm = match resolution {
        ResolutionMode::Fixed { voxel_mm } => normalize_voxel_mm(voxel_mm).effective_mm,
        ResolutionMode::Adaptive { min_mm, max_mm } => {
            let bounds = AdaptiveRange { min_mm, max_mm };
            select_adaptive_voxel_mm(sigma_median, &bounds).effective_mm
        }
    };
    let weighting = FusionWeighting {
        mode: WeightingMode::Huber {
            delta_mm: sigma_p90.max(1e-3),
        },
        sigma_ref_mm: sigma_median.max(1e-3),
        sigma_floor_mm2: 0.0,
    };
    let mut volume = TsdfVolume::new(voxel_mm);
    file.rewind()
        .map_err(|e| format!("rewind derived file: {e}"))?;
    let mut reader = DerivedReader::open(file).map_err(|e| e.to_string())?;
    check_reference(&reader.reference, reference)?;
    let mut previous = None;
    let (mut frames, mut points) = (0, 0);
    let (mut worlds, mut normals) = (Vec::new(), Vec::new());
    while let Some(DerivedRecord::Frame(f)) = reader
        .next_record()
        .map_err(|e| format!("read derived record: {e}"))?
    {
        check_frame(&f, &mut previous)?;
        worlds.clear();
        normals.clear();
        // Column-major 3×4 pose. Translation applies to points only.
        let transform = |p: [f32; 3], translate| {
            std::array::from_fn(|i| {
                let r = (0..3)
                    .map(|j| f64::from(f.pose[j * 3 + i]) * f64::from(p[j]))
                    .sum::<f64>();
                r + if translate {
                    f64::from(f.pose[9 + i])
                } else {
                    0.0
                }
            })
        };
        worlds.extend(f.points.iter().map(|&p| transform(p, true)));
        normals.extend(f.normals.iter().map(|&n| transform(n, false)));
        // Each call advances the voxel observation clock once, regardless of
        // how many points in this single frame splat onto a voxel.
        volume
            .integrate_points_world_weighted(
                &worlds,
                &normals,
                None,
                None,
                Some(&f.sigmas_mm),
                2.5,
                &weighting,
            )
            .map_err(|error| format!("derived TSDF rejected frame {}: {error}", f.frame_seq))?;
        frames += 1;
        points += worlds.len();
    }
    if points != expected_points {
        return Err("derived input point count changed between passes".into());
    }
    Ok(DerivedFusion {
        volume,
        stats: DerivedFusionStats {
            frames,
            points,
            sigma_median_mm: sigma_median,
            sigma_p90_mm: sigma_p90,
            voxel_mm,
        },
    })
}

fn check_reference(actual: &RawReference, expected: &RawReference) -> Result<(), String> {
    if actual != expected {
        return Err(format!(
            "derived file references raw recording '{}' ({} bytes, crc {:08x}), expected '{}' ({} bytes, crc {:08x})",
            actual.name,
            actual.size_bytes,
            actual.crc32,
            expected.name,
            expected.size_bytes,
            expected.crc32,
        ));
    }
    Ok(())
}

fn check_frame(frame: &FrameDerived, previous: &mut Option<i64>) -> Result<(), String> {
    let seq = frame.frame_seq;
    if frame.sigmas_mm.is_empty() || frame.sigmas_mm.len() != frame.points.len() {
        return Err(format!(
            "frame {seq} carries no measurement uncertainty — refusing to invent σ"
        ));
    }
    if frame.sigmas_mm.iter().any(|s| !s.is_finite() || *s <= 0.0) {
        return Err(format!(
            "frame {seq} has non-finite or non-positive σ — invalid measurement"
        ));
    }
    if frame.normals.len() != frame.points.len() {
        return Err(format!("frame {seq} carries no per-point normals"));
    }
    if frame.tracking_quality <= 0.0
        || !frame.tracking_quality.is_finite()
        || frame.pose.iter().any(|p| !p.is_finite())
    {
        return Err(format!("frame {seq} has no valid tracked pose"));
    }
    if previous.is_some_and(|prior| frame.timestamp_us <= prior) {
        return Err(format!(
            "frame {seq} has a duplicate or out-of-order observation timestamp"
        ));
    }
    *previous = Some(frame.timestamp_us);
    Ok(())
}

/// A distinct experimental result type so the old global-σ diagnostic cannot
/// be mistaken for a spatially adaptive volume.
pub struct SpatialDerivedFusion {
    pub volume: scan_slam::tsdf::adaptive_topology::AdaptiveTsdf,
    pub frames: usize,
    pub points: usize,
    pub coarse_mm: f64,
    pub fine_mm: f64,
}

/// Two passes over immutable Derived observations: decide local root levels,
/// then integrate the same measured observations into one shared TSDF field.
pub fn fuse_spatial_from_derived(
    path: &Path,
    bounds: AdaptiveRange,
    reference: &RawReference,
    sample_budget: usize,
) -> Result<SpatialDerivedFusion, String> {
    use scan_slam::tsdf::adaptive_topology::{
        AdaptiveFusionSettings, AdaptiveObservation, AdaptiveTopology, AdaptiveTsdf,
    };
    use std::collections::BTreeMap;
    let (fine_mm, coarse_mm) = bounds.two_level_mm()?;
    let (fine_mm, coarse_mm) = (f64::from(fine_mm), f64::from(coarse_mm));
    let mut file =
        BufReader::new(std::fs::File::open(path).map_err(|e| format!("open derived file: {e}"))?);
    let convert = |frame: &FrameDerived| -> Result<Vec<AdaptiveObservation>, String> {
        let transform = |p: [f32; 3], translate| -> [f64; 3] {
            std::array::from_fn(|i| {
                let a = (0..3)
                    .map(|j| f64::from(frame.pose[j * 3 + i]) * f64::from(p[j]))
                    .sum::<f64>();
                a + if translate {
                    f64::from(frame.pose[9 + i])
                } else {
                    0.0
                }
            })
        };
        frame
            .points
            .iter()
            .zip(&frame.normals)
            .zip(&frame.sigmas_mm)
            .map(|((&p, &n), &sigma)| {
                let position_mm = transform(p, true);
                let normal = transform(n, false);
                let len = normal.iter().map(|x| x * x).sum::<f64>().sqrt();
                if !len.is_finite()
                    || len <= 1e-9
                    || !position_mm
                        .iter()
                        .all(|v| v.is_finite() && v.abs() < coarse_mm * 99_999_900.0)
                {
                    return Err(format!(
                        "frame {} has invalid adaptive geometry",
                        frame.frame_seq
                    ));
                }
                Ok(AdaptiveObservation {
                    position_mm,
                    unit_normal: normal.map(|v| v / len),
                    sigma_mm: f64::from(sigma),
                })
            })
            .collect()
    };
    #[derive(Default)]
    struct Evidence {
        frames: usize,
        last: Option<i64>,
        normals: [f64; 3],
        count: usize,
        largest_sigma: f64,
    }
    let mut evidence: BTreeMap<[i32; 3], Evidence> = BTreeMap::new();
    let mut previous = None;
    let mut reader = DerivedReader::open(&mut file).map_err(|e| e.to_string())?;
    check_reference(&reader.reference, reference)?;
    while let Some(DerivedRecord::Frame(f)) = reader.next_record().map_err(|e| e.to_string())? {
        check_frame(&f, &mut previous)?;
        for observation in convert(&f)? {
            let key = observation
                .position_mm
                .map(|v| (v / coarse_mm).floor() as i32);
            let site = evidence.entry(key).or_default();
            if site.last != Some(f.timestamp_us) {
                site.frames += 1;
                site.last = Some(f.timestamp_us);
            }
            for (s, n) in site.normals.iter_mut().zip(observation.unit_normal) {
                *s += n;
            }
            site.count += 1;
            site.largest_sigma = site.largest_sigma.max(observation.sigma_mm);
            if evidence.len() > sample_budget {
                return Err("adaptive occupied-root budget exceeded".into());
            }
        }
    }
    if evidence.is_empty() {
        return Err("derived file contains no adaptive observations".into());
    }
    let mut roots = BTreeMap::new();
    // Cover the shared metric splat support with a conservative bounded halo.
    let radius = coarse_mm * 1.25;
    let halo = ((radius.hypot(radius) / coarse_mm).ceil()) as i32;
    for (&center, evidence) in &evidence {
        let concentration =
            evidence.normals.iter().map(|v| v * v).sum::<f64>().sqrt() / evidence.count as f64;
        let detail =
            evidence.frames >= 2 && evidence.largest_sigma * 2.0 <= fine_mm && concentration < 0.98;
        for z in -halo..=halo {
            for y in -halo..=halo {
                for x in -halo..=halo {
                    roots
                        .entry([center[0] + x, center[1] + y, center[2] + z])
                        .or_insert(false);
                    if roots.len() > sample_budget {
                        return Err("adaptive halo/root budget exceeded".into());
                    }
                }
            }
        }
        roots.insert(center, detail);
    }
    let roots: Vec<_> = roots.into_iter().collect();
    let topology = AdaptiveTopology::new(&roots, coarse_mm, sample_budget)?;
    let mut volume = AdaptiveTsdf::new(
        topology,
        AdaptiveFusionSettings {
            truncation_mm: radius,
            tangent_radius_mm: radius,
            sigma_ref_mm: fine_mm * 0.5,
            variance_floor_mm2: 1e-8,
            robust: WeightingMode::Huber {
                delta_mm: (fine_mm * 0.1) as f32,
            },
        },
    )?;
    file.rewind()
        .map_err(|e| format!("rewind derived file: {e}"))?;
    let mut reader = DerivedReader::open(file).map_err(|e| e.to_string())?;
    check_reference(&reader.reference, reference)?;
    let mut previous = None;
    let (mut frames, mut points) = (0, 0);
    while let Some(DerivedRecord::Frame(f)) = reader.next_record().map_err(|e| e.to_string())? {
        check_frame(&f, &mut previous)?;
        let obs = convert(&f)?;
        volume.integrate_frame(f.timestamp_us, &obs)?;
        frames += 1;
        points += obs.len();
    }
    Ok(SpatialDerivedFusion {
        volume,
        frames,
        points,
        coarse_mm,
        fine_mm,
    })
}

/// CRC32 of a raw file, for building the expected [`RawReference`].
pub fn raw_reference_for(path: &Path) -> Result<RawReference, String> {
    let file = std::fs::File::open(path).map_err(|e| format!("open raw file: {e}"))?;
    let (size_bytes, crc32) = crc32_reader(file).map_err(|e| format!("read raw file: {e}"))?;
    Ok(RawReference {
        name: path
            .file_name()
            .and_then(|n| n.to_str())
            .ok_or("raw file name not UTF-8")?
            .to_string(),
        size_bytes,
        crc32,
    })
}

#[cfg(test)]
mod t14_tests {
    use super::*;
    use scan_io::derived::{DerivedWriter, FrameDerived};
    use std::io::{Seek, SeekFrom, Write};

    #[test]
    fn measured_mesh_command_round_trips_both_modes_in_native_project() {
        use crate::ops::{SceneStore, handle_mesh_cmd, handle_project_cmd};
        use scan_api::{AppStateSnapshot, MeshCmd, ProjectCmd};
        let dir = std::env::temp_dir().join(format!("raptor-t14-native-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let points: Vec<_> = (-8..=8)
            .flat_map(|x| (-8..=8).map(move |y| [0.2 * x as f32, 0.2 * y as f32, 0.19]))
            .collect();
        let sigmas = vec![0.025; points.len()];
        let (derived, raw) = write_derv(
            &dir,
            &[
                plane_frame(1, &points, &sigmas),
                plane_frame(2, &points, &sigmas),
            ],
            true,
        );
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = Vec::new();
        for mode in [
            ResolutionMode::Fixed { voxel_mm: 0.5 },
            ResolutionMode::Adaptive {
                min_mm: 0.2,
                max_mm: 0.5,
            },
        ] {
            let project_epoch = state.project_epoch;
            handle_mesh_cmd(
                &mut store,
                &mut state,
                &mut events,
                MeshCmd::ReconstructMeasured {
                    method: scan_api::ReplayMethod::Legacy,
                    raw: raw.clone(),
                    derived: derived.clone(),
                    mode,
                    project_epoch,
                },
            )
            .unwrap();
            let preview = state.voxel_preview.as_ref().unwrap();
            assert_eq!(Some(preview.node), state.active_node);
            assert_eq!(preview.project_epoch, project_epoch);
            assert!(!preview.cells.is_empty());
            assert!(
                preview
                    .cells
                    .iter()
                    .all(|cell| cell.size_mm == 0.5 && !cell.fine),
                "planar fixture should have only coarse/fixed cells"
            );
        }
        let path = dir.join("replay.raptor-proj");
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::SaveProject(path.clone()),
        )
        .unwrap();
        let (saved, meta) = scan_io::project::RaptorProject::load_with_metadata(
            std::io::BufReader::new(std::fs::File::open(&path).unwrap()),
        )
        .unwrap();
        assert_eq!(meta.dependencies.len(), 2);
        assert_eq!(saved.nodes.len(), 2);
        for (node, kind) in saved.nodes.iter().zip(["fixed", "adaptive"]) {
            assert!(!node.indices.is_empty());
            assert!(node.iterations[0].algorithm.contains(kind));
        }
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::OpenProject(path),
        )
        .unwrap();
        assert_eq!(state.scene.len(), 2);
        // A dialog opened before a project switch must not mutate this project.
        assert!(
            state.voxel_preview.is_none(),
            "transient cells must not be re-used after opening projects"
        );
        let project_epoch = state.project_epoch.wrapping_add(1);
        let error = handle_mesh_cmd(
            &mut store,
            &mut state,
            &mut events,
            MeshCmd::ReconstructMeasured {
                method: scan_api::ReplayMethod::Legacy,
                raw,
                derived,
                mode: ResolutionMode::Fixed { voxel_mm: 0.5 },
                project_epoch,
            },
        )
        .unwrap_err();
        assert!(error.contains("project changed"));
        assert_eq!(state.scene.len(), 2);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn t14_spatial_replay_integrates_mixed_supported_detail_and_planar_regions() {
        let dir = std::env::temp_dir().join(format!("raptor-t14-mixed-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let points: Vec<_> = (-8..=8)
            .flat_map(|x| (-8..=8).map(move |y| [0.2 * x as f32, 0.2 * y as f32, 0.19]))
            .collect();
        let sigmas = vec![0.025; points.len()];
        let mut f1 = plane_frame(1, &points, &sigmas);
        for (p, n) in f1.points.iter().zip(&mut f1.normals) {
            if p[0] > 0.0 && p[0] < 0.49 && p[1] > 0.0 && p[1] < 0.49 {
                *n = if p[0] < 0.3 {
                    [0.6, 0.0, 0.8]
                } else {
                    [-0.6, 0.0, 0.8]
                };
            }
        }
        let mut f2 = f1.clone();
        f2.frame_seq = 2;
        f2.timestamp_us = 2000;
        let (derv, raw) = write_derv(&dir, &[f1, f2], true);
        let result = fuse_spatial_from_derived(
            &derv,
            AdaptiveRange::default(),
            &raw_reference_for(&raw).unwrap(),
            60_000,
        )
        .unwrap();
        assert_eq!(result.frames, 2);
        assert_eq!(result.points, points.len() * 2);
        assert_eq!((result.coarse_mm, result.fine_mm), (0.5, 0.25));
        assert_eq!(result.volume.topology().fine_leaves, 8);
        assert!(result.volume.topology().coarse_leaves > 8);
        assert!(!result.volume.extract(2).indices.is_empty());
        assert!(result.volume.extract(3).indices.is_empty());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    fn write_derv(
        dir: &std::path::Path,
        frames: &[FrameDerived],
        with_sigmas: bool,
    ) -> (std::path::PathBuf, std::path::PathBuf) {
        // A tiny sealed raw file to reference.
        let raw_path = dir.join("t14.raptor-raw");
        {
            let mut f = std::fs::File::create(&raw_path).unwrap();
            f.write_all(b"RAPTRAW1-fake").unwrap();
        }
        let reference = raw_reference_for(&raw_path).unwrap();
        let derv_path = dir.join("t14.raptor-derv");
        let mut cursor = std::io::Cursor::new(Vec::new());
        {
            let mut w = DerivedWriter::create(&mut cursor, &reference).unwrap();
            for f in frames {
                let mut f2 = f.clone();
                if !with_sigmas {
                    f2.sigmas_mm = vec![0.0; f.points.len()];
                }
                let rec = DerivedRecord::Frame(f2);
                w.write_record(&rec).unwrap();
            }
            w.finish().unwrap();
        }
        let mut cursor = cursor;
        cursor.seek(SeekFrom::Start(0)).unwrap();
        std::fs::write(&derv_path, cursor.into_inner()).unwrap();
        (derv_path, raw_path)
    }

    fn plane_frame(seq: u32, points: &[[f32; 3]], sigmas: &[f32]) -> FrameDerived {
        FrameDerived {
            frame_seq: seq,
            timestamp_us: 1000 * i64::from(seq),
            // FrameDerived stores 3x4 poses by column: the live archive writes
            // `pose[col * 3 + row]` (live.rs), so this is R=I, t=0.  The
            // previous row-major-looking literal made its z normal zero once
            // T14 correctly decoded it as column-major, yielding an empty mesh
            // and a false T14 regression.
            pose: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            tracking_quality: 1.0,
            points: points.to_vec(),
            sigmas_mm: sigmas.to_vec(),
            normals: vec![[0.0, 0.0, 1.0]; points.len()],
        }
    }

    #[test]
    fn t14_sigma_weighted_fusion_beats_uniform_on_mixed_quality() {
        let dir = std::env::temp_dir().join(format!("raptor-t14a-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        // Ground truth: plane z = 0.2 mm. Precise sensor: exact points, σ = 0.01.
        // Noisy sensor: same plane but scattered ±0.4 mm, σ = 0.5.
        let precise: Vec<[f32; 3]> = (-8..=8)
            .flat_map(|x| (-8..=8).map(move |y| [x as f32, y as f32, 0.2]))
            .collect();
        let noisy: Vec<[f32; 3]> = precise
            .iter()
            .enumerate()
            .map(|(i, p)| [p[0], p[1], p[2] + ((i * 37) % 100) as f32 / 125.0 - 0.4])
            .collect();
        let frames = vec![
            plane_frame(1, &precise, &vec![0.01; precise.len()]),
            plane_frame(2, &noisy, &vec![0.50; noisy.len()]),
        ];
        let (derv, raw) = write_derv(&dir, &frames, true);
        let reference = raw_reference_for(&raw).unwrap();

        // σ-weighted fusion (T14 path).
        let weighted =
            fuse_from_derived(&derv, ResolutionMode::Fixed { voxel_mm: 0.5 }, &reference).unwrap();
        // σ-weighted voxels carry a *confidence sum*, not a sample count
        // (documented in tsdf.rs): one full-confidence observation is enough.
        let mesh_w = weighted.volume.extract_mesh(1.0);

        // Legacy uniform fusion of the SAME points, ignoring σ.
        let all: Vec<[f64; 3]> = precise
            .iter()
            .chain(noisy.iter())
            .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
            .collect();
        let nrms = vec![[0.0f64, 0.0, 1.0]; all.len()];
        // ISOLATION: same points, direct integration, same weighting.
        let mut direct = TsdfVolume::new(0.5);
        let w2 = scan_slam::FusionWeighting {
            mode: scan_slam::WeightingMode::Huber { delta_mm: 0.5 },
            sigma_ref_mm: 0.01,
            sigma_floor_mm2: 0.0,
        };
        let sig2: Vec<f32> = precise
            .iter()
            .map(|_| 0.01)
            .chain(noisy.iter().map(|_| 0.5))
            .collect();
        direct
            .integrate_points_world_weighted(&all, &nrms, None, None, Some(&sig2), 2.5, &w2)
            .unwrap();

        let mut legacy = TsdfVolume::new(0.5);
        legacy
            .integrate_points_world(&all, &nrms, None, None, 2.5)
            .unwrap();
        let mesh_l = legacy.extract_mesh(2.0);

        let mean_z = |mesh: &scan_slam::TsdfMesh| -> f32 {
            let inner: Vec<f32> = mesh
                .vertices
                .iter()
                .filter(|v| v[0].abs() <= 6.0 && v[1].abs() <= 6.0)
                .map(|v| v[2])
                .collect();
            inner.iter().sum::<f32>() / inner.len().max(1) as f32
        };
        let z_w = mean_z(&mesh_w);
        let z_l = mean_z(&mesh_l);
        let truth = 0.2f32;
        assert!(
            (z_w - truth).abs() < (z_l - truth).abs(),
            "σ-weighted fusion ({z_w:.3}) must beat uniform ({z_l:.3}) vs truth {truth}"
        );
        assert!((z_w - truth).abs() < 0.08, "σ-weighted z={z_w:.3}");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn t14_two_distinct_frames_meet_two_frame_surface_support() {
        let dir = std::env::temp_dir().join(format!("raptor-t14-support-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let points: Vec<_> = (-5..=5)
            .flat_map(|x| (-5..=5).map(move |y| [x as f32 * 0.5, y as f32 * 0.5, 0.2]))
            .collect();
        let sigma = vec![0.05; points.len()];
        let frames = [
            plane_frame(1, &points, &sigma),
            plane_frame(2, &points, &sigma),
        ];
        let (derv, raw) = write_derv(&dir, &frames, true);
        let fused = fuse_from_derived(
            &derv,
            ResolutionMode::Fixed { voxel_mm: 0.5 },
            &raw_reference_for(&raw).unwrap(),
        )
        .unwrap();
        assert!(!fused.volume.extract_mesh(1.0).indices.is_empty());
        assert!(
            !fused
                .volume
                .extract_mesh_filtered(1.0, 2, 0)
                .indices
                .is_empty(),
            "replay must preserve two independent source-frame observations"
        );
        assert!(
            fused
                .volume
                .extract_mesh_filtered(1.0, 3, 0)
                .indices
                .is_empty()
        );
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn t14_derived_pose_is_column_major_and_moves_the_surface() {
        let dir = std::env::temp_dir().join(format!("raptor-t14-pose-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let points: Vec<[f32; 3]> = (-4..=4)
            .flat_map(|x| (-4..=4).map(move |y| [x as f32, y as f32, 0.2]))
            .collect();
        let mut frame = plane_frame(1, &points, &vec![0.02; points.len()]);
        // Column-major 3x4 layout: t occupies positions 9..12. A row-major
        // decoder would instead turn this into a non-unit rotation and lose the
        // z-normal, recreating the prior false-negative T14 test failure.
        frame.pose[11] = 1.0;
        let (derv, raw) = write_derv(&dir, &[frame], true);
        let fused = fuse_from_derived(
            &derv,
            ResolutionMode::Fixed { voxel_mm: 0.5 },
            &raw_reference_for(&raw).unwrap(),
        )
        .unwrap();
        let mesh = fused.volume.extract_mesh(1.0);
        assert!(!mesh.vertices.is_empty(), "translated plane must extract");
        let mean_z = mesh.vertices.iter().map(|v| v[2]).sum::<f32>() / mesh.vertices.len() as f32;
        assert!(
            (mean_z - 1.2).abs() < 0.08,
            "column-major t.z=1 must move z=0.2 plane to 1.2, got {mean_z}"
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn t14_unknown_sigma_is_rejected_not_invented() {
        let dir = std::env::temp_dir().join(format!("raptor-t14b-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let pts = vec![[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0]];
        let frames = vec![plane_frame(1, &pts, &[0.02, 0.02])];
        let (derv, raw) = write_derv(&dir, &frames, false);
        let reference = raw_reference_for(&raw).unwrap();
        let err =
            match fuse_from_derived(&derv, ResolutionMode::Fixed { voxel_mm: 0.5 }, &reference) {
                Err(e) => e,
                Ok(_) => panic!("expected the no-σ frame to be rejected"),
            };
        // The writer already refuses length-mismatched σ; a zero-σ frame
        // encodes and must be rejected here — unknown ≠ invented.
        assert!(
            err.contains("non-positive"),
            "error must reject invalid measurements, got: {err}"
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn t14_adaptive_voxel_tracks_measured_sigma() {
        // Precise measurements select fine voxels, noisy ones coarse — bounded
        // by the configured adaptive range.
        let fine = select_adaptive_voxel_mm(
            0.01,
            &AdaptiveRange {
                min_mm: 0.20,
                max_mm: 0.50,
            },
        );
        let coarse = select_adaptive_voxel_mm(
            0.4,
            &AdaptiveRange {
                min_mm: 0.20,
                max_mm: 0.50,
            },
        );
        assert!(fine.effective_mm < coarse.effective_mm);
        assert!(fine.effective_mm >= 0.20);
        assert!(coarse.effective_mm <= 0.50);
        // Noisy beyond the range: clamped to max, and reported as clamped.
        let clamped = select_adaptive_voxel_mm(
            5.0,
            &AdaptiveRange {
                min_mm: 0.20,
                max_mm: 0.50,
            },
        );
        assert_eq!(clamped.effective_mm, 0.50);

        // End-to-end: the same derived data fused with Adaptive resolution
        // yields the σ-driven voxel.
        let dir = std::env::temp_dir().join(format!("raptor-t14c-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let pts: Vec<[f32; 3]> = (0..64)
            .map(|i| [i as f32 % 8.0, i as f32 / 8.0, 0.0])
            .collect();
        let frames = vec![plane_frame(1, &pts, &vec![0.02; pts.len()])];
        let (derv, raw) = write_derv(&dir, &frames, true);
        let reference = raw_reference_for(&raw).unwrap();
        let fused = fuse_from_derived(
            &derv,
            ResolutionMode::Adaptive {
                min_mm: 0.20,
                max_mm: 0.50,
            },
            &reference,
        )
        .unwrap();
        assert_eq!(fused.stats.frames, 1);
        assert_eq!(fused.stats.points, 64);
        assert!((fused.stats.sigma_median_mm - 0.02).abs() < 1e-6);
        assert!(
            (fused.stats.voxel_mm - 0.2).abs() < 0.01,
            "σ=0.02 → voxel ≈ 0.05 requested, clamped to min 0.20: got {}",
            fused.stats.voxel_mm
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn t14_reference_mismatch_is_rejected() {
        let dir = std::env::temp_dir().join(format!("raptor-t14d-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let pts = vec![[0.0f32, 0.0, 0.0]];
        let frames = vec![plane_frame(1, &pts, &[0.02])];
        let (derv, raw) = write_derv(&dir, &frames, true);
        let mut wrong = raw_reference_for(&raw).unwrap();
        wrong.size_bytes += 1;
        let err = match fuse_from_derived(&derv, ResolutionMode::Fixed { voxel_mm: 0.5 }, &wrong) {
            Err(e) => e,
            Ok(_) => panic!("expected the reference mismatch to be rejected"),
        };
        assert!(err.contains("references raw recording"), "{err}");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
