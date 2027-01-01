//! Guided Tier-3 hardware benchmark worker (`triangle-v1`, emits `bench-v1` JSON).
//!
//! Recognizes the 3D-printed `bench-target-v1.stl` target from its 9 asymmetric 6 mm
//! retro-reflective markers via [`GlobalMarkerMap`], guides the operator along the 7
//! canonical camera waypoints (`Pos 1 -> Pos 7`), records real-time hardware/tracking/
//! throughput telemetry, and exports a `bench-v1` JSON report comparable via
//! `scan-cli bench compare`.

use std::fs;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use scan_api::{ScanMode, ScannerId, TrackingMode};
use scan_cal::triangulate::triangulate_laser_frame;
use scan_compute::compute::{
    ComputeProfile, CpuMarkerDetector, CpuStripeExtractor, DepthPipeline, MarkerConfig,
    MarkerDetector, StripeConfig, StripeExtractor, StripeOrientation, TsdfConfig,
    VulkanMarkerDetector, VulkanStripeExtractor,
};
use scan_compute::gpu::DeviceChoice;
use scan_geom::SmoothStrength;
use scan_driver::sync::StereoSynchronizer;
use scan_driver::{ScannerRegistry, SessionConfig, SessionPacket};
use scan_slam::{GlobalMarkerMap, Pose3, TsdfVolume, math};
use serde_json::{Value, json};

use crate::fusion_worker::{FusionWorker, IntegrateJob};

const TARGET_SPEC_6MM_JSON: &str = include_str!("../../../benchmarks/targets/bench-target-v1-6mm.json");
const TARGET_STL_6MM_BYTES: &[u8] = include_bytes!("../../../benchmarks/targets/bench-target-v1-6mm.stl");
const TARGET_SPEC_3MM_JSON: &str = include_str!("../../../benchmarks/targets/bench-target-v1-3mm.json");
const TARGET_STL_3MM_BYTES: &[u8] = include_bytes!("../../../benchmarks/targets/bench-target-v1-3mm.stl");
const TARGET_SPEC_MIXED_JSON: &str = include_str!("../../../benchmarks/targets/bench-target-v1-mixed.json");
const TARGET_STL_MIXED_BYTES: &[u8] = include_bytes!("../../../benchmarks/targets/bench-target-v1-mixed.stl");

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TargetVariant {
    #[default]
    Mm6,
    Mm3,
    Mixed,
}

impl TargetVariant {
    pub fn label(self) -> &'static str {
        match self {
            Self::Mm6 => "6 mm (9×)",
            Self::Mm3 => "3 mm (12×)",
            Self::Mixed => "Mixed 3+6 mm (9×)",
        }
    }

    pub fn spec_json(self) -> &'static str {
        match self {
            Self::Mm6 => TARGET_SPEC_6MM_JSON,
            Self::Mm3 => TARGET_SPEC_3MM_JSON,
            Self::Mixed => TARGET_SPEC_MIXED_JSON,
        }
    }

    pub fn stl_bytes(self) -> &'static [u8] {
        match self {
            Self::Mm6 => TARGET_STL_6MM_BYTES,
            Self::Mm3 => TARGET_STL_3MM_BYTES,
            Self::Mixed => TARGET_STL_MIXED_BYTES,
        }
    }

    pub fn load_spec(self) -> Result<BenchmarkTargetSpec, String> {
        BenchmarkTargetSpec::from_json_str(self.spec_json())
    }
}

/// Scan-vs-STL repeatability & tracking consistency summary (not CMM metrology).
#[derive(Debug, Clone)]
pub struct AccuracySummary {
    pub fused_vertices: usize,
    pub fused_triangles: usize,
    pub stl_rms_mm: f64,
    pub stl_p95_mm: f64,
    pub stl_max_mm: f64,
    pub mean_marker_rms_mm: f64,
    pub loop_closure_err_mm: f64,
}

#[derive(Debug, Clone)]
struct StlTri {
    v0: [f64; 3],
    e1: [f64; 3],
    e2: [f64; 3],
    normal: [f64; 3],
}

#[derive(Debug, Clone)]
struct SimStlMesh {
    tris: Vec<StlTri>,
    aabb_min: [f64; 3],
    aabb_max: [f64; 3],
}

impl SimStlMesh {
    fn from_binary_stl(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() < 84 {
            return Err("STL buffer too short".into());
        }
        let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        if bytes.len() < 84 + count * 50 {
            return Err("STL buffer truncated".into());
        }
        let mut tris = Vec::with_capacity(count);
        let mut aabb_min = [f64::INFINITY; 3];
        let mut aabb_max = [f64::NEG_INFINITY; 3];
        let read_f32 = |off: usize| -> f64 {
            f32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]]) as f64
        };
        for i in 0..count {
            let base = 84 + i * 50;
            let n = [read_f32(base), read_f32(base + 4), read_f32(base + 8)];
            let v0 = [read_f32(base + 12), read_f32(base + 16), read_f32(base + 20)];
            let v1 = [read_f32(base + 24), read_f32(base + 28), read_f32(base + 32)];
            let v2 = [read_f32(base + 36), read_f32(base + 40), read_f32(base + 44)];
            for v in [v0, v1, v2] {
                for a in 0..3 {
                    aabb_min[a] = aabb_min[a].min(v[a]);
                    aabb_max[a] = aabb_max[a].max(v[a]);
                }
            }
            tris.push(StlTri {
                v0,
                e1: math::sub(v1, v0),
                e2: math::sub(v2, v0),
                normal: math::normalize(n),
            });
        }
        Ok(Self {
            tris,
            aabb_min,
            aabb_max,
        })
    }

    fn hits_aabb(&self, orig: [f64; 3], dir: [f64; 3]) -> bool {
        let mut tmin = 0.0_f64;
        let mut tmax = 1000.0_f64;
        for a in 0..3 {
            if dir[a].abs() < 1e-12 {
                if orig[a] < self.aabb_min[a] || orig[a] > self.aabb_max[a] {
                    return false;
                }
            } else {
                let inv = 1.0 / dir[a];
                let mut t1 = (self.aabb_min[a] - orig[a]) * inv;
                let mut t2 = (self.aabb_max[a] - orig[a]) * inv;
                if t1 > t2 {
                    std::mem::swap(&mut t1, &mut t2);
                }
                tmin = tmin.max(t1);
                tmax = tmax.min(t2);
                if tmin > tmax {
                    return false;
                }
            }
        }
        true
    }

    /// Closest front-facing Möller–Trumbore ray-triangle hit on the STL mesh.
    fn raycast(&self, orig: [f64; 3], dir: [f64; 3]) -> Option<([f64; 3], [f64; 3])> {
        if !self.hits_aabb(orig, dir) {
            return None;
        }
        let mut best_t = f64::INFINITY;
        let mut best_n = [0.0; 3];
        for tri in &self.tris {
            if math::dot(tri.normal, dir) >= -1e-4 {
                continue;
            }
            let pvec = math::cross(dir, tri.e2);
            let det = math::dot(tri.e1, pvec);
            if det.abs() < 1e-10 {
                continue;
            }
            let inv_det = 1.0 / det;
            let tvec = math::sub(orig, tri.v0);
            let u = math::dot(tvec, pvec) * inv_det;
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            let qvec = math::cross(tvec, tri.e1);
            let v = math::dot(dir, qvec) * inv_det;
            if v < 0.0 || u + v > 1.0 {
                continue;
            }
            let t = math::dot(tri.e2, qvec) * inv_det;
            if t > 50.0 && t < best_t {
                best_t = t;
                best_n = tri.normal;
            }
        }
        if best_t.is_finite() {
            Some((math::add(orig, math::scale(dir, best_t)), best_n))
        } else {
            None
        }
    }

    /// Cast a 7-line blue-laser fan from `pose` (target-from-camera) onto the STL mesh.
    /// Returns hit points and surface normals in the camera's local frame (ready for TSDF),
    /// plus world-frame 3D hit points for live 3D viewport rendering.
    fn simulate_7line_laser_scan(
        &self,
        pose: &Pose3,
        inv_pose: &Pose3,
        samples_per_line: usize,
    ) -> (Vec<[f64; 3]>, Vec<[f64; 3]>, Vec<[f32; 3]>) {
        let mut pts_cam = Vec::new();
        let mut norms_cam = Vec::new();
        let mut hits_world_3d = Vec::new();
        let orig = pose.t;
        // 7 parallel blue laser fan angles across ±6 deg horizontal, ±7 deg vertical
        for line_i in 0..7 {
            let ax = ((line_i as f64 - 3.0) / 3.0) * 0.11;
            for s in 0..samples_per_line {
                let frac = if samples_per_line > 1 {
                    (s as f64 / (samples_per_line - 1) as f64) * 2.0 - 1.0
                } else {
                    0.0
                };
                let ay = frac * 0.12;
                let dir_cam = math::normalize([ax, ay, 1.0]);
                let dir_world = math::normalize(math::mat3_mul_vec(&pose.r, dir_cam));
                if let Some((hit_w, norm_w)) = self.raycast(orig, dir_world) {
                    pts_cam.push(inv_pose.transform_point(hit_w));
                    norms_cam.push(math::normalize(math::mat3_mul_vec(&inv_pose.r, norm_w)));
                    hits_world_3d.push([hit_w[0] as f32, hit_w[1] as f32, hit_w[2] as f32]);
                }
            }
        }
        (pts_cam, norms_cam, hits_world_3d)
    }

    /// Nearest unsigned distance (mm) from point `p` to the STL triangle mesh.
    fn nearest_distance_mm(&self, p: [f64; 3]) -> f64 {
        let mut best_sq = f64::INFINITY;
        for tri in &self.tris {
            let d2 = point_to_triangle_dist_sq(p, tri.v0, tri.e1, tri.e2);
            if d2 < best_sq {
                best_sq = d2;
            }
        }
        best_sq.sqrt()
    }

    /// Evaluate Scan-vs-STL repeatability RMS/p95/max (mm) over up to 500 uniformly sampled mesh vertices.
    fn evaluate_accuracy(
        &self,
        tsdf: &TsdfVolume,
        marker_rms_samples: &[f64],
        loop_closure_err_mm: f64,
    ) -> Option<AccuracySummary> {
        let mesh = tsdf.extract_mesh(0.5);
        if mesh.vertices.is_empty() {
            return None;
        }
        let step = (mesh.vertices.len() / 500).max(1);
        let mut dists = Vec::with_capacity((mesh.vertices.len() / step) + 1);
        for v in mesh.vertices.iter().step_by(step) {
            let d = self.nearest_distance_mm([v[0] as f64, v[1] as f64, v[2] as f64]);
            if d.is_finite() {
                dists.push(d);
            }
        }
        if dists.is_empty() {
            return None;
        }
        dists.sort_by(f64::total_cmp);
        let rms = (dists.iter().map(|d| d * d).sum::<f64>() / dists.len() as f64).sqrt();
        let p95 = percentile_unsorted(&dists, 0.95);
        let max = *dists.last().unwrap_or(&0.0);
        let mean_marker_rms = if marker_rms_samples.is_empty() {
            0.0
        } else {
            marker_rms_samples.iter().sum::<f64>() / marker_rms_samples.len() as f64
        };
        Some(AccuracySummary {
            fused_vertices: mesh.vertices.len(),
            fused_triangles: mesh.indices.len(),
            stl_rms_mm: rms,
            stl_p95_mm: p95,
            stl_max_mm: max,
            mean_marker_rms_mm: mean_marker_rms,
            loop_closure_err_mm,
        })
    }
}

fn point_to_triangle_dist_sq(p: [f64; 3], a: [f64; 3], ab: [f64; 3], ac: [f64; 3]) -> f64 {
    let ap = math::sub(p, a);
    let d1 = math::dot(ab, ap);
    let d2 = math::dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return math::dot(ap, ap);
    }
    let b = math::add(a, ab);
    let bp = math::sub(p, b);
    let d3 = math::dot(ab, bp);
    let d4 = math::dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return math::dot(bp, bp);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        let proj = math::add(a, math::scale(ab, v));
        let diff = math::sub(p, proj);
        return math::dot(diff, diff);
    }
    let c = math::add(a, ac);
    let cp = math::sub(p, c);
    let d5 = math::dot(ab, cp);
    let d6 = math::dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return math::dot(cp, cp);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        let proj = math::add(a, math::scale(ac, w));
        let diff = math::sub(p, proj);
        return math::dot(diff, diff);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let proj = math::add(b, math::scale(math::sub(c, b), w));
        let diff = math::sub(p, proj);
        return math::dot(diff, diff);
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let proj = math::add(a, math::add(math::scale(ab, v), math::scale(ac, w)));
    let diff = math::sub(p, proj);
    math::dot(diff, diff)
}

#[derive(Debug, Clone)]
pub struct TargetMarker {
    pub id: u32,
    pub face: String,
    pub center_mm: [f64; 3],
    pub normal: [f64; 3],
    pub diameter_mm: f64,
}

#[derive(Debug, Clone)]
pub struct TargetWaypoint {
    pub id: u32,
    pub label: String,
    pub camera_pos_mm: [f64; 3],
    pub look_at_mm: [f64; 3],
    pub pos_tol_mm: f64,
    pub angle_tol_deg: f64,
    pub target_speed_mm_s: f64,
}

#[derive(Debug, Clone)]
pub struct BenchmarkTargetSpec {
    pub target_id: String,
    pub stl_sha256: String,
    pub markers: Vec<TargetMarker>,
    pub waypoints: Vec<TargetWaypoint>,
}

impl BenchmarkTargetSpec {
    pub fn builtin_triangle_v1() -> Result<Self, String> {
        TargetVariant::Mm6.load_spec()
    }

    pub fn from_json_str(raw: &str) -> Result<Self, String> {
        let v: Value =
            serde_json::from_str(raw).map_err(|e| format!("Invalid target spec JSON: {e}"))?;
        let target_id = v["target_id"]
            .as_str()
            .ok_or("Missing target_id")?
            .to_owned();
        let stl_sha256 = v["stl_sha256"].as_str().unwrap_or("").to_owned();

        let parse_vec3 = |val: &Value| -> Result<[f64; 3], String> {
            let arr = val.as_array().ok_or("Expected 3-element array")?;
            if arr.len() != 3 {
                return Err("Expected 3-element array".into());
            }
            Ok([
                arr[0].as_f64().ok_or("Expected f64")?,
                arr[1].as_f64().ok_or("Expected f64")?,
                arr[2].as_f64().ok_or("Expected f64")?,
            ])
        };

        let mut markers = Vec::new();
        for m in v["markers"].as_array().ok_or("Missing markers array")? {
            markers.push(TargetMarker {
                id: m["id"].as_u64().ok_or("Missing marker id")? as u32,
                face: m["face"].as_str().unwrap_or("").to_owned(),
                center_mm: parse_vec3(&m["center_mm"])?,
                normal: parse_vec3(&m["normal"])?,
                diameter_mm: m["diameter_mm"].as_f64().unwrap_or(6.0),
            });
        }

        let mut waypoints = Vec::new();
        for w in v["waypoints"].as_array().ok_or("Missing waypoints array")? {
            waypoints.push(TargetWaypoint {
                id: w["id"].as_u64().ok_or("Missing waypoint id")? as u32,
                label: w["label"].as_str().unwrap_or("").to_owned(),
                camera_pos_mm: parse_vec3(&w["camera_pos_mm"])?,
                look_at_mm: parse_vec3(&w["look_at_mm"])?,
                pos_tol_mm: w["pos_tol_mm"].as_f64().unwrap_or(25.0),
                angle_tol_deg: w["angle_tol_deg"].as_f64().unwrap_or(12.0),
                target_speed_mm_s: w["target_speed_mm_s"].as_f64().unwrap_or(100.0),
            });
        }

        if markers.len() < 4 || waypoints.len() < 2 {
            return Err("Target spec needs >= 4 markers and >= 2 waypoints".into());
        }
        Ok(Self {
            target_id,
            stl_sha256,
            markers,
            waypoints,
        })
    }

    pub fn build_frozen_marker_map(&self) -> GlobalMarkerMap {
        let mut map = GlobalMarkerMap::new();
        for m in &self.markers {
            map.insert_frozen(m.center_mm, m.normal, m.diameter_mm);
        }
        map
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BenchmarkPhase {
    WaitingForLock,
    Running,
    Completed,
    Stopped,
    Error,
}

#[derive(Debug, Clone)]
pub struct WaypointHit {
    pub waypoint_id: u32,
    pub elapsed_secs: f64,
    pub pos_err_mm: f64,
    pub angle_err_deg: f64,
}

#[derive(Debug, Clone)]
pub struct BenchmarkSnapshot {
    pub phase: BenchmarkPhase,
    pub is_mock: bool,
    pub status_message: String,
    pub last_error: Option<String>,
    pub scanner_label: String,
    pub target: BenchmarkTargetSpec,
    /// Active waypoint index (`0..target.waypoints.len()`).
    pub active_waypoint: usize,
    pub hits: Vec<WaypointHit>,
    /// Live camera pose in target CAD frame (`p_target = R * p_cam + t`), when marker-locked.
    pub camera_pose: Option<Pose3>,
    /// Target waypoint 6-DoF pose in target CAD frame.
    pub target_pose: Pose3,
    /// Live camera position in target CAD frame (mm), when marker-locked.
    pub camera_pos_mm: Option<[f64; 3]>,
    /// Live camera viewing unit direction in target CAD frame, when marker-locked.
    pub camera_dir: Option<[f64; 3]>,
    /// Indices into `target.markers` currently matched.
    pub matched_marker_indices: Vec<usize>,
    pub pos_err_mm: Option<f64>,
    pub angle_err_deg: Option<f64>,
    pub speed_mm_s: f64,
    pub path_err_mm: Option<f64>,
    pub elapsed_secs: f64,
    pub frames_total: u64,
    pub frames_locked: u64,
    pub frames_dropped: u64,
    pub live_fps: f64,
    pub total_points: u64,
    pub points_per_sec: f64,
    pub fused_voxels: usize,
    pub sim_hit_points_3d: Vec<[f32; 3]>,
    pub accuracy: Option<AccuracySummary>,
    pub compute_p50_ms: f64,
    pub report_json: Option<String>,
}

/// Pure, hardware-independent state machine for the guided waypoint benchmark.
pub struct GuidedBenchmarkSession {
    target: BenchmarkTargetSpec,
    is_mock: bool,
    scanner_label: String,
    phase: BenchmarkPhase,
    active_waypoint: usize,
    hits: Vec<WaypointHit>,
    start_time_s: Option<f64>,
    last_time_s: Option<f64>,
    last_pos_mm: Option<[f64; 3]>,
    camera_pose: Option<Pose3>,
    camera_pos_mm: Option<[f64; 3]>,
    camera_dir: Option<[f64; 3]>,
    matched_marker_indices: Vec<usize>,
    pos_err_mm: Option<f64>,
    angle_err_deg: Option<f64>,
    speed_mm_s: f64,
    path_err_mm: Option<f64>,
    frames_total: u64,
    frames_locked: u64,
    frames_dropped: u64,
    total_points: u64,
    fused_voxels: usize,
    sim_hit_points_3d: Vec<[f32; 3]>,
    accuracy: Option<AccuracySummary>,
    marker_rms_samples: Vec<f64>,
    start_lock_pos: Option<[f64; 3]>,
    loop_closure_err_mm: f64,
    compute_ms_samples: Vec<f64>,
    path_err_samples: Vec<f64>,
    speed_samples: Vec<f64>,
    report_json: Option<String>,
}

impl GuidedBenchmarkSession {
    pub fn new(target: BenchmarkTargetSpec, scanner_label: String, is_mock: bool) -> Self {
        Self {
            target,
            is_mock,
            scanner_label,
            phase: BenchmarkPhase::WaitingForLock,
            active_waypoint: 0,
            hits: Vec::new(),
            start_time_s: None,
            last_time_s: None,
            last_pos_mm: None,
            camera_pose: None,
            camera_pos_mm: None,
            camera_dir: None,
            matched_marker_indices: Vec::new(),
            pos_err_mm: None,
            angle_err_deg: None,
            speed_mm_s: 0.0,
            path_err_mm: None,
            frames_total: 0,
            frames_locked: 0,
            frames_dropped: 0,
            total_points: 0,
            fused_voxels: 0,
            sim_hit_points_3d: Vec::new(),
            accuracy: None,
            marker_rms_samples: Vec::new(),
            start_lock_pos: None,
            loop_closure_err_mm: 0.0,
            compute_ms_samples: Vec::new(),
            path_err_samples: Vec::new(),
            speed_samples: Vec::new(),
            report_json: None,
        }
    }

    pub fn phase(&self) -> BenchmarkPhase {
        self.phase
    }

    /// Advance the benchmark by one stereo frame.
    /// `pose_target_from_cam` maps camera-frame points to target CAD frame (`p_target = R * p_cam + t`).
    pub fn process_frame(
        &mut self,
        now_s: f64,
        pose_target_from_cam: Option<Pose3>,
        matched_markers: Vec<usize>,
        frame_points: u64,
        compute_ms: f64,
        dropped_delta: u64,
    ) {
        if matches!(
            self.phase,
            BenchmarkPhase::Completed | BenchmarkPhase::Stopped | BenchmarkPhase::Error
        ) {
            return;
        }

        if self.phase == BenchmarkPhase::Running {
            self.frames_total += 1;
            self.frames_dropped += dropped_delta;
            self.total_points += frame_points;
            if compute_ms.is_finite() && compute_ms >= 0.0 {
                self.compute_ms_samples.push(compute_ms);
            }
        }

        self.matched_marker_indices = matched_markers;

        let Some(pose) = pose_target_from_cam else {
            self.camera_pose = None;
            self.camera_pos_mm = None;
            self.camera_dir = None;
            self.pos_err_mm = None;
            self.angle_err_deg = None;
            self.path_err_mm = None;
            return;
        };

        if self.phase == BenchmarkPhase::Running {
            self.frames_locked += 1;
        }

        let cam_pos = pose.t;
        let cam_dir = math::normalize(math::mat3_mul_vec(&pose.r, [0.0, 0.0, 1.0]));
        self.camera_pose = Some(pose);
        self.camera_pos_mm = Some(cam_pos);
        self.camera_dir = Some(cam_dir);

        if let (Some(prev_t), Some(prev_p)) = (self.last_time_s, self.last_pos_mm) {
            let dt = (now_s - prev_t).max(1e-4);
            let inst_speed = math::norm(math::sub(cam_pos, prev_p)) / dt;
            if inst_speed < 3000.0 {
                self.speed_mm_s = 0.7 * self.speed_mm_s + 0.3 * inst_speed;
                if self.phase == BenchmarkPhase::Running {
                    self.speed_samples.push(inst_speed);
                }
            }
        }
        self.last_time_s = Some(now_s);
        self.last_pos_mm = Some(cam_pos);

        let wp = &self.target.waypoints[self.active_waypoint];
        let pos_err = math::norm(math::sub(cam_pos, wp.camera_pos_mm));
        let ideal_dir = math::normalize(math::sub(wp.look_at_mm, cam_pos));
        let cos_ang = math::dot(cam_dir, ideal_dir).clamp(-1.0, 1.0);
        let angle_err = cos_ang.acos().to_degrees();

        self.pos_err_mm = Some(pos_err);
        self.angle_err_deg = Some(angle_err);

        if self.phase == BenchmarkPhase::Running && self.active_waypoint > 0 {
            let prev_wp = &self.target.waypoints[self.active_waypoint - 1];
            let xtrack = point_to_segment_dist3(cam_pos, prev_wp.camera_pos_mm, wp.camera_pos_mm);
            self.path_err_mm = Some(xtrack);
            self.path_err_samples.push(xtrack);
        }

        let in_zone = pos_err <= wp.pos_tol_mm && angle_err <= wp.angle_tol_deg;
        if in_zone && self.matched_marker_indices.len() >= 4 {
            match self.phase {
                BenchmarkPhase::WaitingForLock => {
                    self.start_time_s = Some(now_s);
                    self.start_lock_pos = Some(cam_pos);
                    self.hits.push(WaypointHit {
                        waypoint_id: wp.id,
                        elapsed_secs: 0.0,
                        pos_err_mm: pos_err,
                        angle_err_deg: angle_err,
                    });
                    self.phase = BenchmarkPhase::Running;
                    self.active_waypoint = 1.min(self.target.waypoints.len() - 1);
                }
                BenchmarkPhase::Running => {
                    let elapsed = (now_s - self.start_time_s.unwrap_or(now_s)).max(0.0);
                    self.hits.push(WaypointHit {
                        waypoint_id: wp.id,
                        elapsed_secs: elapsed,
                        pos_err_mm: pos_err,
                        angle_err_deg: angle_err,
                    });
                    if self.active_waypoint + 1 >= self.target.waypoints.len() {
                        if let Some(sp) = self.start_lock_pos {
                            self.loop_closure_err_mm = math::norm(math::sub(cam_pos, sp));
                        }
                        self.phase = BenchmarkPhase::Completed;
                        self.report_json = Some(self.build_report_json(elapsed));
                    } else {
                        self.active_waypoint += 1;
                    }
                }
                _ => {}
            }
        }
    }

    pub fn snapshot(&self, now_s: f64, status_message: String, last_error: Option<String>) -> BenchmarkSnapshot {
        let elapsed_secs = match (self.start_time_s, self.hits.last(), self.phase) {
            (Some(_), Some(last), BenchmarkPhase::Completed) => last.elapsed_secs,
            (Some(start), _, _) => (now_s - start).max(0.0),
            _ => 0.0,
        };
        let live_fps = if elapsed_secs > 0.05 {
            self.frames_total as f64 / elapsed_secs
        } else {
            0.0
        };
        let points_per_sec = if elapsed_secs > 0.05 {
            self.total_points as f64 / elapsed_secs
        } else {
            0.0
        };
        let active_wp = &self.target.waypoints[self.active_waypoint];
        BenchmarkSnapshot {
            phase: self.phase,
            is_mock: self.is_mock,
            status_message,
            last_error,
            scanner_label: self.scanner_label.clone(),
            target: self.target.clone(),
            active_waypoint: self.active_waypoint,
            hits: self.hits.clone(),
            camera_pose: self.camera_pose,
            target_pose: look_at_pose(active_wp.camera_pos_mm, active_wp.look_at_mm),
            camera_pos_mm: self.camera_pos_mm,
            camera_dir: self.camera_dir,
            matched_marker_indices: self.matched_marker_indices.clone(),
            pos_err_mm: self.pos_err_mm,
            angle_err_deg: self.angle_err_deg,
            speed_mm_s: self.speed_mm_s,
            path_err_mm: self.path_err_mm,
            elapsed_secs,
            frames_total: self.frames_total,
            frames_locked: self.frames_locked,
            frames_dropped: self.frames_dropped,
            live_fps,
            total_points: self.total_points,
            points_per_sec,
            fused_voxels: self.fused_voxels,
            sim_hit_points_3d: self.sim_hit_points_3d.clone(),
            accuracy: self.accuracy.clone(),
            compute_p50_ms: percentile_unsorted(&self.compute_ms_samples, 0.50),
            report_json: self.report_json.clone(),
        }
    }

    pub fn record_marker_rms(&mut self, rms_mm: f64) {
        if rms_mm.is_finite() && rms_mm >= 0.0 {
            self.marker_rms_samples.push(rms_mm);
        }
    }

    pub fn set_accuracy(&mut self, acc: Option<AccuracySummary>) {
        self.accuracy = acc;
        if self.phase == BenchmarkPhase::Completed {
            let elapsed = self.hits.last().map_or(0.0, |h| h.elapsed_secs);
            self.report_json = Some(self.build_report_json(elapsed));
        }
    }

    pub fn set_sim_telemetry(&mut self, fused_voxels: usize, hits_3d: Vec<[f32; 3]>) {
        self.fused_voxels = fused_voxels;
        self.sim_hit_points_3d = hits_3d;
    }

    fn build_report_json(&self, elapsed_secs: f64) -> String {
        let ts = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        let p50 = percentile_unsorted(&self.compute_ms_samples, 0.50);
        let p95 = percentile_unsorted(&self.compute_ms_samples, 0.95);
        let p99 = percentile_unsorted(&self.compute_ms_samples, 0.99);
        let min_ms = self
            .compute_ms_samples
            .iter()
            .copied()
            .reduce(f64::min)
            .unwrap_or(0.0);
        let mean_ms = if self.compute_ms_samples.is_empty() {
            0.0
        } else {
            self.compute_ms_samples.iter().sum::<f64>() / self.compute_ms_samples.len() as f64
        };
        let fps = if elapsed_secs > 0.0 {
            self.frames_total as f64 / elapsed_secs
        } else {
            0.0
        };
        let pts_per_sec = if elapsed_secs > 0.0 {
            self.total_points as f64 / elapsed_secs
        } else {
            0.0
        };
        let lock_pct = if self.frames_total > 0 {
            self.frames_locked as f64 * 100.0 / self.frames_total as f64
        } else {
            0.0
        };
        let drop_pct = if self.frames_total + self.frames_dropped > 0 {
            self.frames_dropped as f64 * 100.0 / (self.frames_total + self.frames_dropped) as f64
        } else {
            0.0
        };
        let mean_path_err = if self.path_err_samples.is_empty() {
            0.0
        } else {
            self.path_err_samples.iter().sum::<f64>() / self.path_err_samples.len() as f64
        };
        let mean_speed = if self.speed_samples.is_empty() {
            0.0
        } else {
            self.speed_samples.iter().sum::<f64>() / self.speed_samples.len() as f64
        };

        let waypoints_json: Vec<Value> = self
            .hits
            .iter()
            .map(|h| {
                json!({
                    "waypoint_id": h.waypoint_id,
                    "elapsed_secs": round3(h.elapsed_secs),
                    "pos_err_mm": round2(h.pos_err_mm),
                    "angle_err_deg": round2(h.angle_err_deg),
                })
            })
            .collect();

        let accuracy_json = self.accuracy.as_ref().map(|a| {
            json!({
                "label": "scan_vs_stl_repeatability",
                "fused_vertices": a.fused_vertices,
                "fused_triangles": a.fused_triangles,
                "stl_rms_mm": round3(a.stl_rms_mm),
                "stl_p95_mm": round3(a.stl_p95_mm),
                "stl_max_mm": round3(a.stl_max_mm),
                "mean_marker_rms_mm": round3(a.mean_marker_rms_mm),
                "loop_closure_err_mm": round2(a.loop_closure_err_mm),
            })
        });

        let report = json!({
            "schema_version": "bench-v1",
            "tier": if self.is_mock { "hardware-guided-mock" } else { "hardware-guided" },
            "workload_id": self.target.target_id,
            "target_stl_sha256": self.target.stl_sha256,
            "timestamp_utc": ts,
            "package_version": env!("CARGO_PKG_VERSION"),
            "build_profile": if cfg!(debug_assertions) { "debug" } else { "release" },
            "host": {
                "arch": std::env::consts::ARCH,
                "os": read_os_name(),
                "cpu": read_cpu_model(),
                "threads": std::thread::available_parallelism().map_or(0, usize::from),
                "ram_mib": read_ram_mib(),
                "scanner": self.scanner_label,
            },
            "guided_metrics": {
                "duration_secs": round3(elapsed_secs),
                "frames_total": self.frames_total,
                "frames_locked": self.frames_locked,
                "frames_dropped": self.frames_dropped,
                "marker_lock_pct": round2(lock_pct),
                "drop_pct": round2(drop_pct),
                "actual_fps": round2(fps),
                "total_points": self.total_points,
                "points_per_sec": round2(pts_per_sec),
                "mean_path_error_mm": round2(mean_path_err),
                "mean_sweep_speed_mm_s": round2(mean_speed),
                "waypoints": waypoints_json,
            },
            "accuracy_metrics": accuracy_json,
            "stages": [
                {
                    "name": "guided_live_frame",
                    "backend": if self.is_mock { "mock" } else { "live" },
                    "device": self.scanner_label,
                    "unit": "frames/s",
                    "iters": self.compute_ms_samples.len(),
                    "p50_ms": round3(p50),
                    "p95_ms": round3(p95),
                    "p99_ms": round3(p99),
                    "min_ms": round3(min_ms),
                    "mean_ms": round3(mean_ms),
                    "throughput_per_sec": round2(fps),
                    "items_per_iter": 1,
                }
            ]
        });
        serde_json::to_string_pretty(&report).unwrap_or_else(|_| "{}".into()) + "\n"
    }
}

/// Result row from a Tier-1 synthetic compute benchmark stage.
#[derive(Debug, Clone)]
pub struct ComputeStageRow {
    pub name: String,
    pub backend: String,
    pub device: String,
    pub unit: String,
    pub iters: usize,
    pub p50_ms: f64,
    pub p95_ms: f64,
    pub throughput_per_sec: f64,
}

#[derive(Debug, Clone)]
pub struct ComputeBenchSnapshot {
    pub running: bool,
    pub progress: f32,
    pub elapsed_secs: f64,
    pub target_secs: f64,
    pub current_stage: String,
    pub status: String,
    pub error: Option<String>,
    pub stages: Vec<ComputeStageRow>,
    pub report_json: Option<String>,
}

/// Background worker running the sustained (~30 s) CPU + Vulkan compute benchmark (`compute-v1`).
pub struct ComputeBenchWorker {
    stop_flag: Arc<AtomicBool>,
    snapshot: Arc<Mutex<ComputeBenchSnapshot>>,
    join: Option<JoinHandle<()>>,
}

impl ComputeBenchWorker {
    pub fn start(target_total_secs: f64) -> Self {
        let total_secs = target_total_secs.clamp(5.0, 120.0);
        let snapshot = Arc::new(Mutex::new(ComputeBenchSnapshot {
            running: true,
            progress: 0.0,
            elapsed_secs: 0.0,
            target_secs: total_secs,
            current_stage: "Initializing...".into(),
            status: format!("Running sustained {total_secs:.0}s CPU + Vulkan compute benchmark..."),
            error: None,
            stages: Vec::new(),
            report_json: None,
        }));
        let snap_clone = Arc::clone(&snapshot);
        let stop_flag = Arc::new(AtomicBool::new(false));
        let stop_clone = Arc::clone(&stop_flag);
        let join = thread::Builder::new()
            .name("bench-compute-worker".into())
            .spawn(move || {
                run_compute_bench_worker(total_secs, snap_clone, stop_clone);
            })
            .expect("spawn bench-compute-worker");
        Self {
            stop_flag,
            snapshot,
            join: Some(join),
        }
    }

    pub fn stop(&mut self) {
        self.stop_flag.store(true, Ordering::Relaxed);
        if let Some(h) = self.join.take() {
            let _ = h.join();
        }
    }

    pub fn snapshot(&self) -> ComputeBenchSnapshot {
        self.snapshot.lock().unwrap().clone()
    }

    pub fn save_report(&self, path: &Path) -> Result<(), String> {
        let snap = self.snapshot();
        let json = snap
            .report_json
            .ok_or("Compute benchmark report not ready yet")?;
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("Create {} failed: {e}", parent.display()))?;
        }
        fs::write(path, json).map_err(|e| format!("Write {} failed: {e}", path.display()))
    }
}

impl Drop for ComputeBenchWorker {
    fn drop(&mut self) {
        self.stop();
    }
}

#[allow(clippy::too_many_arguments)]
fn time_compute_stage_sustained(
    name: &str,
    backend: &str,
    device: &str,
    unit: &str,
    items_per_iter: u64,
    warmup: usize,
    stage_budget: Duration,
    stage_idx: usize,
    total_stages: usize,
    run_start: Instant,
    target_total_secs: f64,
    snapshot: &Arc<Mutex<ComputeBenchSnapshot>>,
    stop_flag: &Arc<AtomicBool>,
    mut f: impl FnMut() -> Result<(), String>,
) -> Result<Option<(ComputeStageRow, Value)>, String> {
    if stop_flag.load(Ordering::Relaxed) {
        return Ok(None);
    }
    let stage_label = format!("{name} ({backend})");
    {
        let mut s = snapshot.lock().unwrap();
        s.current_stage = stage_label.clone();
        s.elapsed_secs = run_start.elapsed().as_secs_f64();
        s.status = format!(
            "Stage {}/{}: {stage_label} (warmup)...",
            stage_idx + 1,
            total_stages
        );
    }
    for _ in 0..warmup {
        if stop_flag.load(Ordering::Relaxed) {
            return Ok(None);
        }
        f()?;
    }

    let mut samples = Vec::with_capacity(256);
    let stage_start = Instant::now();
    let mut last_ui = Instant::now();
    loop {
        if stop_flag.load(Ordering::Relaxed) {
            return Ok(None);
        }
        let iter_start = Instant::now();
        f()?;
        samples.push(iter_start.elapsed().as_secs_f64() * 1000.0);

        let stage_elapsed = stage_start.elapsed();
        if last_ui.elapsed() >= Duration::from_millis(120) {
            let frac = (stage_elapsed.as_secs_f64() / stage_budget.as_secs_f64()).clamp(0.0, 1.0);
            let overall = ((stage_idx as f64 + frac) / total_stages as f64).clamp(0.0, 1.0) as f32;
            let mut s = snapshot.lock().unwrap();
            s.progress = overall;
            s.elapsed_secs = run_start.elapsed().as_secs_f64();
            s.status = format!(
                "Stage {}/{}: {stage_label} · {} iters ({:.1}s / {:.0}s)",
                stage_idx + 1,
                total_stages,
                samples.len(),
                s.elapsed_secs,
                target_total_secs,
            );
            last_ui = Instant::now();
        }
        if stage_elapsed >= stage_budget && samples.len() >= 3 {
            break;
        }
    }

    samples.sort_by(f64::total_cmp);
    let p50 = percentile_unsorted(&samples, 0.50);
    let p95 = percentile_unsorted(&samples, 0.95);
    let p99 = percentile_unsorted(&samples, 0.99);
    let min_ms = samples[0];
    let mean_ms = samples.iter().sum::<f64>() / samples.len() as f64;
    let throughput = if p50 > 0.0 {
        items_per_iter as f64 * 1000.0 / p50
    } else {
        0.0
    };
    let row = ComputeStageRow {
        name: name.to_owned(),
        backend: backend.to_owned(),
        device: device.to_owned(),
        unit: unit.to_owned(),
        iters: samples.len(),
        p50_ms: p50,
        p95_ms: p95,
        throughput_per_sec: throughput,
    };
    let json_val = json!({
        "name": name,
        "backend": backend,
        "device": device,
        "unit": unit,
        "iters": samples.len(),
        "duration_secs": round2(stage_start.elapsed().as_secs_f64()),
        "p50_ms": round3(p50),
        "p95_ms": round3(p95),
        "p99_ms": round3(p99),
        "min_ms": round3(min_ms),
        "mean_ms": round3(mean_ms),
        "throughput_per_sec": round2(throughput),
        "items_per_iter": items_per_iter,
    });
    Ok(Some((row, json_val)))
}

fn run_compute_bench_worker(
    target_total_secs: f64,
    snapshot: Arc<Mutex<ComputeBenchSnapshot>>,
    stop_flag: Arc<AtomicBool>,
) {
    let run_start = Instant::now();
    let cpu_name = read_cpu_model();
    let gpus = scan_compute::gpu::devices();
    let vulkan_ctx = scan_compute::gpu::open_device(&DeviceChoice::Auto)
        .ok()
        .flatten()
        .map(|(ctx, info)| (Arc::new(ctx), info));

    let total_stages = if vulkan_ctx.is_some() { 8 } else { 6 };
    let stage_budget = Duration::from_secs_f64(target_total_secs / total_stages as f64);

    // Deterministic synthetic 7-line stereo pair (1920x1200 x 2)
    let mut stripe_pair = [vec![5u8; 1920 * 1200], vec![5u8; 1920 * 1200]];
    for (eye, image) in stripe_pair.iter_mut().enumerate() {
        for (y, row) in image.as_chunks_mut::<1920>().0.iter_mut().enumerate() {
            for i in 0..7 {
                let x = 160 + i * 245 + y / 16 - eye * 54;
                row[x - 2..=x + 2].copy_from_slice(&[50, 130, 220, 130, 50]);
            }
        }
    }
    let stripe_cfg = StripeConfig::default();

    // Deterministic 16-marker stereo pair
    let mut marker_pair = [vec![12u8; 1920 * 1200], vec![12u8; 1920 * 1200]];
    for (eye, image) in marker_pair.iter_mut().enumerate() {
        let shift = (eye as i32) * 48;
        for gy in 0..4 {
            for gx in 0..4 {
                let cx = 280 + gx * 420 - shift + (gy % 2) * 35;
                let cy = 180 + gy * 280 + (gx % 2) * 25;
                for dy in -12..=12 {
                    let y = (cy + dy) as usize;
                    let row = &mut image[y * 1920..(y + 1) * 1920];
                    for dx in -12..=12 {
                        let d2 = dx * dx + dy * dy;
                        if d2 <= 144 {
                            row[(cx + dx) as usize] = if d2 <= 36 { 248 } else { 210 };
                        }
                    }
                }
            }
        }
    }
    let marker_cfg = MarkerConfig::default();

    // Synthetic 25.6k surface frame for TSDF + Taubin smooth
    let mut surf_pts = Vec::with_capacity(160 * 160);
    let mut surf_norms = Vec::with_capacity(160 * 160);
    for iy in 0..160 {
        let y = (iy as f64 - 80.0) * 0.5;
        for ix in 0..160 {
            let x = (ix as f64 - 80.0) * 0.5;
            let z = 300.0 + 4.0 * (x * 0.08).sin() * (y * 0.08).cos();
            let dzdx = 4.0 * 0.08 * (x * 0.08).cos() * (y * 0.08).cos();
            let dzdy = -4.0 * 0.08 * (x * 0.08).sin() * (y * 0.08).sin();
            let len = (dzdx * dzdx + dzdy * dzdy + 1.0).sqrt();
            surf_pts.push([x, y, z]);
            surf_norms.push([dzdx / len, dzdy / len, -1.0 / len]);
        }
    }

    let mut stage_json = Vec::new();
    let mut stage_idx = 0usize;
    let push_stage = |row: ComputeStageRow, val: Value, stage_json: &mut Vec<Value>, done_idx: usize| {
        stage_json.push(val);
        let mut s = snapshot.lock().unwrap();
        s.stages.push(row);
        s.progress = (done_idx as f32 / total_stages as f32).clamp(0.0, 1.0);
        s.elapsed_secs = run_start.elapsed().as_secs_f64();
    };

    let run = (|| -> Result<bool, String> {
        let ext_cpu = CpuStripeExtractor;
        let Some((r, v)) = time_compute_stage_sustained(
            "stripe_extract_1920x1200", "cpu", &cpu_name, "stereo_pairs/s", 1, 2,
            stage_budget, stage_idx, total_stages, run_start, target_total_secs, &snapshot, &stop_flag,
            || {
                let out = ext_cpu.extract_stereo(&stripe_pair[0], &stripe_pair[1], 1920, 1200, &stripe_cfg)?;
                std::hint::black_box(out);
                Ok(())
            },
        )? else { return Ok(false); };
        stage_idx += 1;
        push_stage(r, v, &mut stage_json, stage_idx);

        let det_cpu = CpuMarkerDetector;
        let Some((r, v)) = time_compute_stage_sustained(
            "marker_detect_1920x1200", "cpu", &cpu_name, "stereo_pairs/s", 1, 2,
            stage_budget, stage_idx, total_stages, run_start, target_total_secs, &snapshot, &stop_flag,
            || {
                let b0 = det_cpu.detect_blobs(&marker_pair[0], 1920, 1200, None, &marker_cfg, StripeOrientation::Vertical);
                let b1 = det_cpu.detect_blobs(&marker_pair[1], 1920, 1200, None, &marker_cfg, StripeOrientation::Vertical);
                std::hint::black_box((b0, b1));
                Ok(())
            },
        )? else { return Ok(false); };
        stage_idx += 1;
        push_stage(r, v, &mut stage_json, stage_idx);

        if let Some((ctx, info)) = &vulkan_ctx {
            let gpu_label = format!("{} ({})", info.name, info.driver);
            let ext_vk = VulkanStripeExtractor::new(Arc::clone(ctx));
            let Some((r, v)) = time_compute_stage_sustained(
                "stripe_extract_1920x1200", "vulkan", &gpu_label, "stereo_pairs/s", 1, 3,
                stage_budget, stage_idx, total_stages, run_start, target_total_secs, &snapshot, &stop_flag,
                || {
                    let out = ext_vk.extract_stereo(&stripe_pair[0], &stripe_pair[1], 1920, 1200, &stripe_cfg)?;
                    std::hint::black_box(out);
                    Ok(())
                },
            )? else { return Ok(false); };
            stage_idx += 1;
            push_stage(r, v, &mut stage_json, stage_idx);

            let det_vk = VulkanMarkerDetector::new(Arc::clone(ctx));
            let Some((r, v)) = time_compute_stage_sustained(
                "marker_detect_1920x1200", "vulkan", &gpu_label, "stereo_pairs/s", 1, 3,
                stage_budget, stage_idx, total_stages, run_start, target_total_secs, &snapshot, &stop_flag,
                || {
                    let b0 = det_vk.detect_blobs(&marker_pair[0], 1920, 1200, None, &marker_cfg, StripeOrientation::Vertical);
                    let b1 = det_vk.detect_blobs(&marker_pair[1], 1920, 1200, None, &marker_cfg, StripeOrientation::Vertical);
                    std::hint::black_box((b0, b1));
                    Ok(())
                },
            )? else { return Ok(false); };
            stage_idx += 1;
            push_stage(r, v, &mut stage_json, stage_idx);
        }

        let pose = Pose3::identity();
        let mut last_vol = TsdfVolume::new(0.5);
        let Some((r, v)) = time_compute_stage_sustained(
            "tsdf_integrate_0.5mm", "cpu", &cpu_name, "frames/s", 1, 1,
            stage_budget, stage_idx, total_stages, run_start, target_total_secs, &snapshot, &stop_flag,
            || {
                let mut vol = TsdfVolume::new(0.5);
                vol.integrate_points(&surf_pts, &surf_norms, None, &pose);
                last_vol = vol;
                Ok(())
            },
        )? else { return Ok(false); };
        stage_idx += 1;
        push_stage(r, v, &mut stage_json, stage_idx);

        let mut mesh = last_vol.extract_mesh(0.5);
        let tris = mesh.indices.len() as u64;
        let Some((r, v)) = time_compute_stage_sustained(
            "tsdf_extract_0.5mm", "cpu", &cpu_name, "extracts/s", 1, 1,
            stage_budget, stage_idx, total_stages, run_start, target_total_secs, &snapshot, &stop_flag,
            || {
                mesh = last_vol.extract_mesh(0.5);
                std::hint::black_box(mesh.indices.len());
                Ok(())
            },
        )? else { return Ok(false); };
        stage_idx += 1;
        push_stage(r, v, &mut stage_json, stage_idx);

        let base_verts = mesh.vertices.clone();
        let indices = mesh.indices.clone();
        let Some((r, v)) = time_compute_stage_sustained(
            "geom_taubin_smooth_medium", "cpp", &cpu_name, "tris/s", tris, 1,
            stage_budget, stage_idx, total_stages, run_start, target_total_secs, &snapshot, &stop_flag,
            || {
                let mut verts = base_verts.clone();
                scan_geom::taubin_smooth_preset(&mut verts, &indices, SmoothStrength::Medium);
                std::hint::black_box(verts);
                Ok(())
            },
        )? else { return Ok(false); };
        stage_idx += 1;
        push_stage(r, v, &mut stage_json, stage_idx);

        // Real end-to-end scan-backend pipeline (DepthPipeline + GlobalMarkerMap + FusionWorker)
        // Validates real backend optimizations using deterministic mock stereo + STL frames.
        let (e2e_pipeline, e2e_backend, e2e_device) = match &vulkan_ctx {
            Some((ctx, info)) => (
                DepthPipeline::vulkan(Arc::clone(ctx), ComputeProfile::default()),
                "vulkan+backend",
                format!("{} + {}", info.name, cpu_name),
            ),
            None => (
                DepthPipeline::cpu_reference(ComputeProfile::default()),
                "cpu+backend",
                cpu_name.clone(),
            ),
        };
        let target_spec = TargetVariant::Mm6.load_spec()?;
        let stl = SimStlMesh::from_binary_stl(TargetVariant::Mm6.stl_bytes())?;
        let marker_map = target_spec.build_frozen_marker_map();
        let wp0 = &target_spec.waypoints[0];
        let true_pose = look_at_pose(wp0.camera_pos_mm, wp0.look_at_mm);
        let inv_true = true_pose.inverse();
        let obs_cam: Vec<[f64; 3]> = target_spec
            .markers
            .iter()
            .filter(|m| {
                let to_cam = math::normalize(math::sub(wp0.camera_pos_mm, m.center_mm));
                math::dot(m.normal, to_cam) > 0.12
            })
            .map(|m| inv_true.transform_point(m.center_mm))
            .collect();
        let (sim_pts_cam, sim_norms_cam, _) = stl.simulate_7line_laser_scan(&true_pose, &inv_true, 24);
        let sim_pts_world: Vec<[f64; 3]> = sim_pts_cam.iter().map(|&p| true_pose.transform_point(p)).collect();
        let sim_norms_world: Vec<[f64; 3]> = sim_norms_cam
            .iter()
            .map(|&n| math::normalize(math::mat3_mul_vec(&true_pose.r, n)))
            .collect();
        let sim_view_dirs: Vec<[f64; 3]> = sim_pts_world
            .iter()
            .map(|&p| math::normalize(math::sub(true_pose.t, p)))
            .collect();

        let mut fusion = FusionWorker::new(0.5);
        let mut frame_idx = 0u64;
        let Some((r, v)) = time_compute_stage_sustained(
            "backend_e2e_fusion_pipeline",
            e2e_backend,
            &e2e_device,
            "frames/s",
            1,
            2,
            stage_budget,
            stage_idx,
            total_stages,
            run_start,
            target_total_secs,
            &snapshot,
            &stop_flag,
            || {
                let stripes = e2e_pipeline.extract_stripes_stereo(&stripe_pair[0], &stripe_pair[1], 1920, 1200)?;
                let blobs = e2e_pipeline.detect_blobs(&marker_pair[0], 1920, 1200, None);
                std::hint::black_box((stripes, blobs));
                let loc = marker_map.localize_with_diameters(&obs_cam, None, Some(true_pose), 1.4, 1.6, 4);
                std::hint::black_box(loc);
                frame_idx += 1;
                if !fusion.try_integrate(IntegrateJob {
                    check_marker_pose: false,
                    imu_turn: None,
                    timeline: None,
                    manual_mode: false,
                    detail_active: false,
                    points: sim_pts_world.clone(),
                    normals: sim_norms_world.clone(),
                    colors: None,
                    view_dirs: Some(sim_view_dirs.clone()),
                    marker_holes: Vec::new(),
                    truncation_voxels: TsdfConfig::default().truncation_voxels,
                    frame_index: frame_idx,
                    noise: scan_api::NoiseFilter::default(),
                    budget_mib: None,
                    min_weight: 0.5,
                    min_obs_frames: 1,
                    max_voxels: 500_000,
                }) {
                    return Err("Fusion queue full: incomplete benchmark".into());
                }
                let inbox = fusion.poll_inbox();
                std::hint::black_box(inbox);
                Ok(())
            },
        )? else { return Ok(false); };
        fusion.flush_final();
        stage_idx += 1;
        push_stage(r, v, &mut stage_json, stage_idx);

        Ok(true)
    })();

    let ts = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());

    let mut s = snapshot.lock().unwrap();
    s.running = false;
    s.elapsed_secs = run_start.elapsed().as_secs_f64();
    match run {
        Ok(true) => {
            s.progress = 1.0;
            let gpu_list: Vec<Value> = gpus
                .iter()
                .enumerate()
                .map(|(i, g)| json!({"index": i, "name": g.name, "driver": g.driver}))
                .collect();
            let report = json!({
                "schema_version": "bench-v1",
                "tier": "compute",
                "workload_id": "compute-v1",
                "duration_secs": round2(s.elapsed_secs),
                "timestamp_utc": ts,
                "package_version": env!("CARGO_PKG_VERSION"),
                "build_profile": if cfg!(debug_assertions) { "debug" } else { "release" },
                "host": {
                    "arch": std::env::consts::ARCH,
                    "os": read_os_name(),
                    "cpu": cpu_name,
                    "threads": std::thread::available_parallelism().map_or(0, usize::from),
                    "ram_mib": read_ram_mib(),
                    "vulkan_gpus": gpu_list,
                },
                "stages": stage_json,
            });
            s.report_json = Some(
                serde_json::to_string_pretty(&report).unwrap_or_else(|_| "{}".into()) + "\n",
            );
            s.status = format!(
                "Compute benchmark complete ({:.1}s) — bench-v1 JSON ready",
                s.elapsed_secs
            );
        }
        Ok(false) => {
            s.status = "Compute benchmark stopped by user".into();
        }
        Err(e) => {
            s.error = Some(e);
            s.status = "Compute benchmark failed".into();
        }
    }
}

/// Background worker running either a live scanner or a deterministic mock path simulation.
pub struct BenchmarkWorker {
    stop_flag: Arc<AtomicBool>,
    snapshot: Arc<Mutex<BenchmarkSnapshot>>,
    join: Option<JoinHandle<()>>,
}

impl BenchmarkWorker {
    pub fn start_mock() -> Self {
        Self::start_mock_variant(TargetVariant::Mm6)
    }

    pub fn start_mock_variant(variant: TargetVariant) -> Self {
        let target = variant.load_spec().expect("embedded target spec must be valid");
        let session = GuidedBenchmarkSession::new(
            target.clone(),
            format!("Mock Raptor ({})", variant.label()),
            true,
        );
        let init_snap = session.snapshot(0.0, "Simulating guided path (Pos 1 -> Pos 7)...".into(), None);
        let snapshot = Arc::new(Mutex::new(init_snap));
        let stop_flag = Arc::new(AtomicBool::new(false));

        let snap_clone = Arc::clone(&snapshot);
        let stop_clone = Arc::clone(&stop_flag);

        let join = thread::Builder::new()
            .name("bench-mock-worker".into())
            .spawn(move || {
                run_mock_loop(variant, target, snap_clone, stop_clone, true);
            })
            .expect("spawn bench-mock-worker");

        Self {
            stop_flag,
            snapshot,
            join: Some(join),
        }
    }

    pub fn start_live(scanner_id: ScannerId) -> Self {
        Self::start_live_variant(scanner_id, TargetVariant::Mm6)
    }

    pub fn start_live_variant(scanner_id: ScannerId, variant: TargetVariant) -> Self {
        let target = variant.load_spec().expect("embedded target spec must be valid");
        let label = format!("Live ({})", scanner_id.0);
        let session = GuidedBenchmarkSession::new(target.clone(), label.clone(), false);
        let init_snap = session.snapshot(0.0, "Connecting to scanner...".into(), None);
        let snapshot = Arc::new(Mutex::new(init_snap));
        let stop_flag = Arc::new(AtomicBool::new(false));

        let snap_clone = Arc::clone(&snapshot);
        let stop_clone = Arc::clone(&stop_flag);

        let join = thread::Builder::new()
            .name("bench-live-worker".into())
            .spawn(move || {
                run_live_loop(scanner_id, variant, target, snap_clone, stop_clone);
            })
            .expect("spawn bench-live-worker");

        Self {
            stop_flag,
            snapshot,
            join: Some(join),
        }
    }

    pub fn snapshot(&self) -> BenchmarkSnapshot {
        self.snapshot.lock().unwrap().clone()
    }

    pub fn stop(&mut self) {
        self.stop_flag.store(true, Ordering::Relaxed);
        if let Some(h) = self.join.take() {
            let _ = h.join();
        }
    }

    pub fn save_report(&self, path: &Path) -> Result<(), String> {
        let snap = self.snapshot();
        let json = snap
            .report_json
            .ok_or("Benchmark report not ready (complete all waypoints first)")?;
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("Create {} failed: {e}", parent.display()))?;
        }
        fs::write(path, json).map_err(|e| format!("Write {} failed: {e}", path.display()))
    }
}

impl Drop for BenchmarkWorker {
    fn drop(&mut self) {
        self.stop();
    }
}

pub fn look_at_pose(cam_pos: [f64; 3], look_at: [f64; 3]) -> Pose3 {
    let z_axis = math::normalize(math::sub(look_at, cam_pos));
    let up_ref = if z_axis[2].abs() > 0.95 {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let x_axis = math::normalize(math::cross(z_axis, up_ref));
    let y_axis = math::cross(z_axis, x_axis);
    Pose3 {
        r: [
            [x_axis[0], y_axis[0], z_axis[0]],
            [x_axis[1], y_axis[1], z_axis[1]],
            [x_axis[2], y_axis[2], z_axis[2]],
        ],
        t: cam_pos,
    }
}

fn run_mock_loop(
    variant: TargetVariant,
    target: BenchmarkTargetSpec,
    snapshot: Arc<Mutex<BenchmarkSnapshot>>,
    stop_flag: Arc<AtomicBool>,
    realtime: bool,
) {
    let stl = match SimStlMesh::from_binary_stl(variant.stl_bytes()) {
        Ok(m) => m,
        Err(e) => {
            let mut s = snapshot.lock().unwrap();
            s.phase = BenchmarkPhase::Error;
            s.last_error = Some(format!("Failed to parse embedded STL: {e}"));
            return;
        }
    };
    let marker_map = target.build_frozen_marker_map();
    let mut tsdf = TsdfVolume::new(0.5);
    let mut session = GuidedBenchmarkSession::new(
        target.clone(),
        format!("Mock Raptor ({})", variant.label()),
        true,
    );
    let mut prev_pose: Option<Pose3> = None;
    let t0 = Instant::now();
    let wps = &target.waypoints;
    let seg_duration = 1.15_f64; // smooth ~8s simulated orbit across 7 waypoints
    let mut frame = 0;

    while !stop_flag.load(Ordering::Relaxed) && session.phase() != BenchmarkPhase::Completed {
        let now_s = if realtime { t0.elapsed().as_secs_f64() } else { frame as f64 / 30.0 };
        frame += 1;
        if now_s > 0.35 + seg_duration * (wps.len() - 1) as f64 + 0.5 {
            let mut s = snapshot.lock().unwrap();
            s.phase = BenchmarkPhase::Error;
            s.last_error = Some(format!("Mock missed waypoint {}", session.active_waypoint + 1));
            return;
        }
        let (pos, look) = if now_s < 0.35 {
            let u = (now_s / 0.35).clamp(0.0, 1.0);
            let start = [
                wps[0].camera_pos_mm[0] - 40.0 * (1.0 - u),
                wps[0].camera_pos_mm[1] - 30.0 * (1.0 - u),
                wps[0].camera_pos_mm[2] + 20.0 * (1.0 - u),
            ];
            (start, wps[0].look_at_mm)
        } else {
            let run_t = now_s - 0.35;
            let seg = ((run_t / seg_duration) as usize).min(wps.len().saturating_sub(2));
            let frac = ((run_t - seg as f64 * seg_duration) / seg_duration).clamp(0.0, 1.0);
            let a = wps[seg].camera_pos_mm;
            let b = wps[seg + 1].camera_pos_mm;
            let p = [
                a[0] + (b[0] - a[0]) * frac + (run_t * 3.1).sin() * 2.5,
                a[1] + (b[1] - a[1]) * frac + (run_t * 2.7).cos() * 2.5,
                a[2] + (b[2] - a[2]) * frac,
            ];
            (p, wps[seg + 1].look_at_mm)
        };

        let frame_start = Instant::now();
        let true_pose = look_at_pose(pos, look);
        let inv_true = true_pose.inverse();

        // 1. Project front-facing triangle-v1 markers into camera frame with realistic 0.05 mm noise
        let obs_cam: Vec<[f64; 3]> = target
            .markers
            .iter()
            .enumerate()
            .filter(|(_, m)| {
                let to_cam = math::normalize(math::sub(pos, m.center_mm));
                math::dot(m.normal, to_cam) > 0.12
            })
            .map(|(idx, m)| {
                let mut p = inv_true.transform_point(m.center_mm);
                let phase = now_s * 17.0 + idx as f64 * 1.9;
                p[0] += phase.sin() * 0.04;
                p[1] += phase.cos() * 0.04;
                p[2] += (phase * 1.3).sin() * 0.05;
                p
            })
            .collect();

        // 2. Run REAL 6-DoF marker constellation localization
        let loc = marker_map.localize_with_diameters(&obs_cam, None, prev_pose.take(), 1.4, 1.6, 4);
        let (pose_opt, matched_ids) = match loc {
            Some(m) => {
                prev_pose = Some(m.pose);
                session.record_marker_rms(m.rms_mm);
                (Some(m.pose), m.matched_indices)
            }
            None => (None, Vec::new()),
        };

        // 3. Raycast 7 blue-laser lines onto the ACTUAL embedded STL mesh & fuse into TSDF
        let (pts_cam, norms_cam, hits_3d) = stl.simulate_7line_laser_scan(&true_pose, &inv_true, 18);
        let frame_points = pts_cam.len() as u64;
        if let Some(est_pose) = pose_opt
            && session.phase() == BenchmarkPhase::Running
            && !pts_cam.is_empty()
        {
            tsdf.integrate_points(&pts_cam, &norms_cam, None, &est_pose);
        }

        let compute_ms = frame_start.elapsed().as_secs_f64() * 1000.0;
        session.set_sim_telemetry(tsdf.voxel_count(), hits_3d);
        session.process_frame(now_s, pose_opt, matched_ids, frame_points, compute_ms, 0);

        if session.phase() == BenchmarkPhase::Completed {
            let acc = stl.evaluate_accuracy(
                &tsdf,
                &session.marker_rms_samples,
                session.loop_closure_err_mm,
            );
            session.set_accuracy(acc);
        }

        let status = match session.phase() {
            BenchmarkPhase::WaitingForLock => "Mock (STL): locking onto Pos 1...".into(),
            BenchmarkPhase::Running => format!(
                "Mock (STL): Pos {} / {} — {} ({} voxels)",
                session.active_waypoint + 1,
                wps.len(),
                wps[session.active_waypoint].label,
                tsdf.voxel_count()
            ),
            BenchmarkPhase::Completed => format!(
                "Mock STL benchmark complete ({} voxels fused) — bench-v1 report ready",
                tsdf.voxel_count()
            ),
            _ => "Stopped".into(),
        };
        *snapshot.lock().unwrap() = session.snapshot(now_s, status, None);
        if realtime { thread::sleep(Duration::from_millis(33)); }
    }
}

fn run_live_loop(
    scanner_id: ScannerId,
    variant: TargetVariant,
    target: BenchmarkTargetSpec,
    snapshot: Arc<Mutex<BenchmarkSnapshot>>,
    stop_flag: Arc<AtomicBool>,
) {
    let stl = SimStlMesh::from_binary_stl(variant.stl_bytes()).ok();
    let registry = ScannerRegistry::with_builtin_drivers();
    let dev = match registry
        .discover_all()
        .map_err(|e| format!("USB discovery failed: {e}"))
        .and_then(|devices| {
            devices
                .into_iter()
                .find(|d| d.info.id == scanner_id)
                .ok_or_else(|| format!("Scanner '{}' not found on USB", scanner_id.0))
        }) {
        Ok(d) => d,
        Err(e) => {
            let mut s = snapshot.lock().unwrap();
            s.phase = BenchmarkPhase::Error;
            s.last_error = Some(e);
            s.status_message = "Disconnected".into();
            return;
        }
    };

    let Some(driver) = registry.driver_for(&dev.info.driver_id) else {
        let mut s = snapshot.lock().unwrap();
        s.phase = BenchmarkPhase::Error;
        s.last_error = Some(format!("Driver '{}' not registered", dev.info.driver_id));
        return;
    };

    let (cal, _blobs) = match driver.load_calibration(&dev, ScanMode::BlueLaser7Line) {
        Ok(c) => c,
        Err(e) => {
            let mut s = snapshot.lock().unwrap();
            s.phase = BenchmarkPhase::Error;
            s.last_error = Some(format!("Read factory calibration failed: {e}"));
            return;
        }
    };

    let cfg = SessionConfig {
        scan_mode: ScanMode::BlueLaser7Line,
        tracking_mode: TrackingMode::Marker,
        exposure_us: 2700,
        gain: 1000,
        enable_rgb: false,
        enable_imu: false,
        start_armed: false,
        ..Default::default()
    };

    let scanner_session = match driver.start_session_cancellable(&dev, cfg, Arc::clone(&stop_flag)) {
        Ok(s) => s,
        Err(e) => {
            let mut s = snapshot.lock().unwrap();
            s.phase = BenchmarkPhase::Error;
            s.last_error = Some(format!("Open scanner session failed: {e}"));
            return;
        }
    };
    let _ = scanner_session.set_white_led_level(0);
    let _ = scanner_session.set_laser_enabled(true);

    let scanner_label = format!("{} (FW {})", dev.info.product_name, dev.firmware_version);
    let marker_map = target.build_frozen_marker_map();
    let marker_det = CpuMarkerDetector;
    let marker_cfg = MarkerConfig::default();
    let stripe_ext = CpuStripeExtractor;
    let stripe_cfg = StripeConfig::default();
    let mut bench = GuidedBenchmarkSession::new(target.clone(), scanner_label, false);
    let mut tsdf = TsdfVolume::new(0.5);
    let mut sync = StereoSynchronizer::with_tolerance_us(15_000);
    let mut prev_pose: Option<Pose3> = None;
    let t0 = Instant::now();

    while !stop_flag.load(Ordering::Relaxed) && bench.phase() != BenchmarkPhase::Completed {
        let Some(pkt) = scanner_session.try_recv() else {
            thread::sleep(Duration::from_millis(2));
            continue;
        };
        if !matches!(pkt, SessionPacket::Ir1 { .. } | SessionPacket::Ir2 { .. }) {
            continue;
        }
        let Some(pair) = sync.push(pkt) else {
            continue;
        };
        let (
            SessionPacket::Ir1 { width, height, gray8: g1, .. },
            SessionPacket::Ir2 { gray8: g2, .. },
        ) = (pair.ir1, pair.ir2)
        else {
            continue;
        };

        let frame_start = Instant::now();
        let b1 = marker_det.detect_blobs(&g1, width, height, Some(&cal), &marker_cfg, StripeOrientation::Vertical);
        let b2 = marker_det.detect_blobs(&g2, width, height, Some(&cal), &marker_cfg, StripeOrientation::Vertical);
        let obs_3d = marker_det.triangulate_stereo(&b1, &b2, &cal, &marker_cfg);

        // After a lost frame, reacquire globally rather than reusing a stale pose.
        let loc = marker_map.localize_with_diameters(&obs_3d, None, prev_pose.take(), 1.4, 1.6, 4);
        let (pose_opt, matched_ids) = match loc {
            Some(m) => {
                prev_pose = Some(m.pose);
                bench.record_marker_rms(m.rms_mm);
                (Some(m.pose), m.matched_indices)
            }
            None => (None, Vec::new()),
        };

        let mut frame_points = 0u64;
        if bench.phase() == BenchmarkPhase::Running
            && let Some(est_pose) = pose_opt
            && let Ok(rows) = stripe_ext.extract_single(&g1, width, height, &stripe_cfg)
        {
            let pts = triangulate_laser_frame(
                &rows,
                stripe_cfg.row_stride as usize,
                &cal.ir1_intrinsics,
                &cal.ir1_distortion,
                &cal.laser_planes,
                100.0,
                500.0,
            );
            frame_points = pts.len() as u64;
            if !pts.is_empty() {
                let norms = vec![[0.0, 0.0, -1.0]; pts.len()];
                tsdf.integrate_points(&pts, &norms, None, &est_pose);
            }
        }

        let compute_ms = frame_start.elapsed().as_secs_f64() * 1000.0;
        let now_s = t0.elapsed().as_secs_f64();
        bench.set_sim_telemetry(tsdf.voxel_count(), Vec::new());
        bench.process_frame(now_s, pose_opt, matched_ids, frame_points, compute_ms, 0);

        if bench.phase() == BenchmarkPhase::Completed
            && let Some(ref stl_mesh) = stl
        {
            let acc = stl_mesh.evaluate_accuracy(
                &tsdf,
                &bench.marker_rms_samples,
                bench.loop_closure_err_mm,
            );
            bench.set_accuracy(acc);
        }

        let status = match bench.phase() {
            BenchmarkPhase::WaitingForLock => {
                if bench.camera_pos_mm.is_some() {
                    "Target recognized! Move into Pos 1 (Start / Front Lock)".into()
                } else {
                    "Aim at triangle-v1 target (>= 4 markers visible)...".into()
                }
            }
            BenchmarkPhase::Running => format!(
                "Waypoint {} / {} — {}",
                bench.active_waypoint + 1,
                target.waypoints.len(),
                target.waypoints[bench.active_waypoint].label
            ),
            BenchmarkPhase::Completed => "Benchmark complete — bench-v1 report ready".into(),
            _ => "Stopped".into(),
        };
        *snapshot.lock().unwrap() = bench.snapshot(now_s, status, None);
    }

    let _ = scanner_session.set_laser_enabled(false);
    drop(scanner_session);
    if stop_flag.load(Ordering::Relaxed) && bench.phase() != BenchmarkPhase::Completed {
        let mut s = snapshot.lock().unwrap();
        s.phase = BenchmarkPhase::Stopped;
        s.status_message = "Stopped by user".into();
    }
}

fn point_to_segment_dist3(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let ab = math::sub(b, a);
    let l2 = math::dot(ab, ab);
    if l2 < 1e-12 {
        return math::norm(math::sub(p, a));
    }
    let t = (math::dot(math::sub(p, a), ab) / l2).clamp(0.0, 1.0);
    let proj = math::add(a, math::scale(ab, t));
    math::norm(math::sub(p, proj))
}

fn percentile_unsorted(samples: &[f64], p: f64) -> f64 {
    if samples.is_empty() {
        return 0.0;
    }
    let mut s = samples.to_vec();
    s.sort_by(f64::total_cmp);
    let idx = ((s.len() - 1) as f64 * p).round() as usize;
    s[idx.min(s.len() - 1)]
}

fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn read_cpu_model() -> String {
    fs::read_to_string("/proc/cpuinfo")
        .ok()
        .and_then(|s| {
            s.lines().find_map(|l| {
                l.strip_prefix("model name")?
                    .split_once(':')
                    .map(|(_, v)| v.trim().to_owned())
            })
        })
        .unwrap_or_else(|| "unknown".to_owned())
}

fn read_ram_mib() -> u64 {
    fs::read_to_string("/proc/meminfo")
        .ok()
        .and_then(|s| {
            s.lines().find_map(|l| {
                l.strip_prefix("MemTotal:")?
                    .split_whitespace()
                    .next()?
                    .parse::<u64>()
                    .ok()
            })
        })
        .map_or(0, |kib| kib / 1024)
}

fn read_os_name() -> String {
    fs::read_to_string("/etc/os-release")
        .ok()
        .and_then(|s| {
            s.lines().find_map(|l| {
                let v = l.strip_prefix("PRETTY_NAME=")?;
                Some(v.trim_matches('"').to_owned())
            })
        })
        .unwrap_or_else(|| std::env::consts::OS.to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_triangle_v1_loads_and_localizes_from_synthetic_markers() {
        let spec = BenchmarkTargetSpec::builtin_triangle_v1().unwrap();
        assert_eq!(spec.target_id, "triangle-v1-6mm");
        assert_eq!(spec.markers.len(), 9);
        assert_eq!(spec.waypoints.len(), 7);

        let map = spec.build_frozen_marker_map();
        assert_eq!(map.len(), 9);

        // Project all markers facing the camera at Waypoint 1 (top + front = 5 markers)
        let wp0 = &spec.waypoints[0];
        let true_pose = look_at_pose(wp0.camera_pos_mm, wp0.look_at_mm);
        let inv_pose = true_pose.inverse();
        let obs_cam: Vec<[f64; 3]> = spec
            .markers
            .iter()
            .filter(|m| {
                let to_cam = math::normalize(math::sub(wp0.camera_pos_mm, m.center_mm));
                math::dot(m.normal, to_cam) > 0.1
            })
            .map(|m| inv_pose.transform_point(m.center_mm))
            .collect();
        assert!(obs_cam.len() >= 5, "Expected >= 5 visible markers from Pos 1, got {}", obs_cam.len());

        let matched = map
            .localize_with_diameters(&obs_cam, None, None, 1.0, 1.0, 4)
            .expect("triangle-v1 must localize unambiguously from 5 markers");
        assert!(matched.matched_indices.len() >= 5);
        let pos_err = math::norm(math::sub(matched.pose.t, true_pose.t));
        assert!(pos_err < 0.1, "Expected < 0.1 mm pose error, got {pos_err}");
    }

    #[test]
    #[ignore = "sustained benchmark; requires an idle machine"]
    fn sustained_compute_finishes_with_fusion() {
        let mut worker = ComputeBenchWorker::start(30.0);
        worker.join.take().unwrap().join().unwrap();
        let snap = worker.snapshot();
        assert!(!snap.running && snap.error.is_none(), "{:?}", snap.error);
        let report: serde_json::Value = serde_json::from_str(&snap.report_json.unwrap()).unwrap();
        assert_eq!(report["schema_version"], "bench-v1");
        for stage in report["stages"].as_array().unwrap() {
            eprintln!("SUSTAINED {} {} {}", stage["name"], stage["backend"], stage["p50_ms"]);
        }
        assert!(report["stages"].as_array().unwrap().iter().any(|s| s["name"].as_str().is_some_and(|s| s.contains("e2e"))));
    }

    #[test]
    fn mock_orbit_finishes_with_real_marker_localization() {
        for variant in [TargetVariant::Mm6, TargetVariant::Mm3, TargetVariant::Mixed] {
            let target = variant.load_spec().unwrap();
            let session = GuidedBenchmarkSession::new(target.clone(), "Mock".into(), true);
            let state = Arc::new(Mutex::new(session.snapshot(0.0, String::new(), None)));
            run_mock_loop(variant, target, state.clone(), Default::default(), false);
            let snap = state.lock().unwrap();
            assert_eq!(snap.phase, BenchmarkPhase::Completed, "{variant:?}: {:?}", snap.last_error);
            assert_eq!(snap.hits.len(), 7);
            assert!(snap.report_json.is_some());
        }
    }

    #[test]
    fn guided_session_completes_all_waypoints_and_emits_bench_v1_json() {
        let spec = BenchmarkTargetSpec::builtin_triangle_v1().unwrap();
        let mut session = GuidedBenchmarkSession::new(spec.clone(), "UnitTest Scanner".into(), true);
        let mut t = 0.0;
        for wp in &spec.waypoints {
            let pose = look_at_pose(wp.camera_pos_mm, wp.look_at_mm);
            session.process_frame(t, Some(pose), vec![0, 1, 2, 3, 4], 1500, 2.5, 0);
            t += 1.0;
        }
        assert_eq!(session.phase(), BenchmarkPhase::Completed);
        let snap = session.snapshot(t, "done".into(), None);
        assert_eq!(snap.hits.len(), 7);
        let report_str = snap.report_json.expect("bench-v1 JSON report must be present");
        let parsed: Value = serde_json::from_str(&report_str).unwrap();
        assert_eq!(parsed["schema_version"].as_str(), Some("bench-v1"));
        assert_eq!(parsed["workload_id"].as_str(), Some("triangle-v1-6mm"));
        assert_eq!(parsed["guided_metrics"]["waypoints"].as_array().unwrap().len(), 7);
    }

    #[test]
    fn embedded_stl_raycast_hits_triangle_and_fuses_tsdf() {
        for variant in [TargetVariant::Mm6, TargetVariant::Mm3, TargetVariant::Mixed] {
            let spec = variant.load_spec().unwrap();
            let stl = SimStlMesh::from_binary_stl(variant.stl_bytes()).unwrap();
            let wp0 = &spec.waypoints[0];
            let pose = look_at_pose(wp0.camera_pos_mm, wp0.look_at_mm);
            let inv = pose.inverse();
            let (pts, norms, hits_3d) = stl.simulate_7line_laser_scan(&pose, &inv, 18);
            assert!(pts.len() >= 20, "[{variant:?}] Expected >= 20 laser hits, got {}", pts.len());
            assert_eq!(pts.len(), norms.len());
            assert_eq!(pts.len(), hits_3d.len());
            let mut tsdf = TsdfVolume::new(0.5);
            tsdf.integrate_points(&pts, &norms, None, &pose);
            assert!(tsdf.voxel_count() > 0);
            let acc = stl.evaluate_accuracy(&tsdf, &[0.05], 0.5).unwrap();
            assert!(acc.stl_rms_mm < 1.0, "[{variant:?}] Expected < 1.0 mm RMS, got {}", acc.stl_rms_mm);
        }
    }
}
