//! Shared 3D projection, clickable marker picking, surface point picking, and Box/Lasso hit-testing.

use egui::{Pos2, Rect};
use scan_api::{AppStateSnapshot, DetectedMarker, ScannerBackend, SceneNodeId};
use scan_compute::OrbitCamera;

use crate::interaction::PickedPoint;

pub fn transform_point(m: [[f32; 4]; 4], p: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * p[0] + m[1][0] * p[1] + m[2][0] * p[2] + m[3][0],
        m[0][1] * p[0] + m[1][1] * p[1] + m[2][1] * p[2] + m[3][1],
        m[0][2] * p[0] + m[1][2] * p[1] + m[2][2] * p[2] + m[3][2],
    ]
}

pub fn transform_normal(m: [[f32; 4]; 4], n: [f32; 3]) -> [f32; 3] {
    let x = m[0][0] * n[0] + m[1][0] * n[1] + m[2][0] * n[2];
    let y = m[0][1] * n[0] + m[1][1] * n[1] + m[2][1] * n[2];
    let z = m[0][2] * n[0] + m[1][2] * n[1] + m[2][2] * n[2];
    let len = (x * x + y * y + z * z).sqrt();
    if len > 1e-6 {
        [x / len, y / len, z / len]
    } else {
        n
    }
}

pub fn collect_node_markers(
    backend: &dyn ScannerBackend,
    snap: &AppStateSnapshot,
    node_id: SceneNodeId,
) -> Vec<DetectedMarker> {
    if let Some(pc) = backend.point_cloud_buffer(node_id)
        && !pc.markers.is_empty()
    {
        return pc.markers.clone();
    }
    if snap.active_node == Some(node_id) && !snap.markers.is_empty() {
        return snap.markers.clone();
    }
    Vec::new()
}

pub fn project_to_screen(
    camera: &OrbitCamera,
    rect: Rect,
    aspect: f32,
    wp: [f32; 3],
) -> Option<Pos2> {
    let uv = camera.project_point_uv(wp, aspect)?;
    Some(Pos2::new(
        rect.left() + uv[0] * rect.width(),
        rect.top() + uv[1] * rect.height(),
    ))
}

/// Pick the closest front-most 3D marker under `cursor` within `max_radius_px`.
/// Returns `(marker_index, world_position_mm)`.
pub fn pick_marker(
    camera: &OrbitCamera,
    rect: Rect,
    aspect: f32,
    model: [[f32; 4]; 4],
    markers: &[DetectedMarker],
    cursor: Pos2,
    max_radius_px: f32,
) -> Option<(usize, [f32; 3])> {
    let r2 = max_radius_px * max_radius_px;
    let mut best: Option<(f32, f32, usize, [f32; 3])> = None;
    for (idx, m) in markers.iter().enumerate() {
        let wp = transform_point(model, m.position_mm);
        if let Some(sp) = project_to_screen(camera, rect, aspect, wp) {
            let d2_px = sp.distance_sq(cursor);
            if d2_px <= r2 {
                let depth2 = camera.pick_depth_squared(wp);
                let better = match best {
                    None => true,
                    Some((best_d2, best_depth2, _, _)) => {
                        d2_px + 9.0 < best_d2
                            || ((d2_px - best_d2).abs() <= 9.0 && depth2 < best_depth2)
                    }
                };
                if better {
                    best = Some((d2_px, depth2, idx, wp));
                }
            }
        }
    }
    best.map(|(_, _, idx, wp)| (idx, wp))
}

/// Pick the front-most 3D vertex under `cursor` within `max_radius_px`, returning local-space coordinates.
pub fn pick_surface_point(
    camera: &OrbitCamera,
    rect: Rect,
    aspect: f32,
    model: [[f32; 4]; 4],
    positions: &[[f32; 3]],
    cursor: Pos2,
    max_radius_px: f32,
) -> Option<[f32; 3]> {
    pick_surface_index(camera, rect, aspect, model, positions, cursor, max_radius_px)
        .map(|i| positions[i])
}

pub(super) fn pick_surface_index(
    camera: &OrbitCamera,
    rect: Rect,
    aspect: f32,
    model: [[f32; 4]; 4],
    positions: &[[f32; 3]],
    cursor: Pos2,
    max_radius_px: f32,
) -> Option<usize> {
    let r2 = max_radius_px * max_radius_px;
    let mut best: Option<(f32, usize)> = None;
    for (i, &p) in positions.iter().enumerate() {
        let wp = transform_point(model, p);
        if let Some(sp) = project_to_screen(camera, rect, aspect, wp) {
            let d2_px = sp.distance_sq(cursor);
            if d2_px <= r2 {
                let depth2 = camera.pick_depth_squared(wp);
                if best.is_none_or(|(bd, _)| depth2 < bd) {
                    best = Some((depth2, i));
                }
            }
        }
    }
    best.map(|(_, p)| p)
}

#[allow(clippy::too_many_arguments)]
pub fn pick_point_or_marker(
    camera: &OrbitCamera,
    rect: Rect,
    aspect: f32,
    model: [[f32; 4]; 4],
    backend: &dyn ScannerBackend,
    node_id: SceneNodeId,
    markers: &[DetectedMarker],
    cursor: Pos2,
    snap_to_markers: bool,
) -> Option<PickedPoint> {
    if snap_to_markers
        && let Some((mi, _wp)) = pick_marker(camera, rect, aspect, model, markers, cursor, 18.0)
    {
        return Some(PickedPoint {
            pos_mm: markers[mi].position_mm,
            marker_index: Some(mi),
        });
    }
    let positions: Option<&[[f32; 3]]> = backend
        .point_cloud_buffer(node_id)
        .map(|pc| pc.positions.as_slice())
        .or_else(|| backend.mesh_buffer(node_id).map(|m| m.positions.as_slice()));
    if let Some(pts) = positions
        && let Some(pos_mm) = pick_surface_point(camera, rect, aspect, model, pts, cursor, 14.0)
    {
        return Some(PickedPoint {
            pos_mm,
            marker_index: None,
        });
    }
    None
}

pub fn hit_test_points(
    camera: &OrbitCamera,
    rect: Rect,
    aspect: f32,
    model: [[f32; 4]; 4],
    positions: &[[f32; 3]],
    predicate: impl Fn(Pos2) -> bool,
) -> Vec<u32> {
    let mut hits = Vec::new();
    for (idx, &p) in positions.iter().enumerate() {
        let wp = transform_point(model, p);
        if let Some(uv) = camera.project_point_uv(wp, aspect) {
            let screen = Pos2::new(
                rect.left() + uv[0] * rect.width(),
                rect.top() + uv[1] * rect.height(),
            );
            if predicate(screen) {
                hits.push(idx as u32);
            }
        }
    }
    hits
}

/// Ray-casting 2D point-in-polygon test for freehand Lasso selection.
pub fn point_in_polygon(p: Pos2, poly: &[Pos2]) -> bool {
    let mut inside = false;
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut j = n - 1;
    for i in 0..n {
        let pi = poly[i];
        let pj = poly[j];
        let crosses = ((pi.y > p.y) != (pj.y > p.y))
            && (p.x < (pj.x - pi.x) * (p.y - pi.y) / (pj.y - pi.y + 1e-6) + pi.x);
        if crosses {
            inside = !inside;
        }
        j = i;
    }
    inside
}
