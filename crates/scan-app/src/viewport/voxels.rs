//! Metric diagnostic wireframes projected with the main viewport camera.
use crate::interaction::VoxelDisplay;
use egui::{Align2, Color32, FontId, Painter, Pos2, Rect, Stroke, vec2};
use scan_api::{AdaptiveRange, AppStateSnapshot, ResolutionMode, SceneNode, VoxelDisplayCell};
use scan_compute::{
    OrbitCamera,
    camera::{identity_mat4, mat4_mul, mat4_mul_vec4},
};

type Model = [[f32; 4]; 4];

fn reference_cells(mode: ResolutionMode, target: [f32; 3]) -> Vec<VoxelDisplayCell> {
    match mode {
        ResolutionMode::Fixed { voxel_mm } => vec![VoxelDisplayCell {
            min_mm: target.map(|x| x - voxel_mm * 0.5),
            size_mm: voxel_mm,
            fine: false,
        }],
        ResolutionMode::Adaptive { min_mm, max_mm } => {
            let Ok((fine, max_mm)) = (AdaptiveRange { min_mm, max_mm }).two_level_mm() else {
                return vec![];
            };
            let [x, y, z] = target;
            vec![
                VoxelDisplayCell {
                    min_mm: [x - max_mm * 0.85, y - max_mm * 0.5, z - max_mm * 0.5],
                    size_mm: max_mm,
                    fine: false,
                },
                VoxelDisplayCell {
                    min_mm: [x + max_mm * 0.35, y - fine * 0.5, z - fine * 0.5],
                    size_mm: fine,
                    fine: true,
                },
            ]
        }
    }
}

fn result_cells<'a>(
    snap: &'a AppStateSnapshot,
    nodes: &[(&SceneNode, Model)],
) -> Option<(&'a [VoxelDisplayCell], Model)> {
    let data = snap.voxel_preview.as_ref()?;
    if data.project_epoch != snap.project_epoch
        || snap.active_node != Some(data.node)
        || data.cells.is_empty()
    {
        return None;
    }
    let (_, model) = nodes
        .iter()
        .find(|(node, _)| node.id == data.node && node.visible)?;
    Some((&data.cells, *model))
}

fn live_cells<'a>(
    snap: &'a AppStateSnapshot,
    nodes: &[(&SceneNode, Model)],
) -> Option<(&'a [scan_api::LiveVoxelDiagnostic], Model)> {
    let data = snap.device.live_voxels.as_ref()?;
    if data.project_epoch != snap.project_epoch || data.cells.is_empty() {
        return None;
    }
    let (_, model) = nodes
        .iter()
        .find(|(node, _)| node.id == data.node && node.visible)?;
    Some((&data.cells, *model))
}

fn corners(cell: VoxelDisplayCell) -> [[f32; 3]; 8] {
    std::array::from_fn(|i| {
        std::array::from_fn(|axis| {
            cell.min_mm[axis]
                + if i & (1 << axis) == 0 {
                    0.0
                } else {
                    cell.size_mm
                }
        })
    })
}

/// Zoom the same 3D camera (not a pixel-space magnifier).
pub(super) fn focus(
    camera: &mut OrbitCamera,
    display: VoxelDisplay,
    snap: &AppStateSnapshot,
    nodes: &[(&SceneNode, Model)],
) -> bool {
    let size = match display {
        VoxelDisplay::Off => return false,
        VoxelDisplay::Reference => {
            let cells = reference_cells(snap.mesh_resolution, camera.target);
            let Some(cell) = cells.first() else {
                return false;
            };
            cell.size_mm
        }
        VoxelDisplay::Live => {
            let Some((cells, model)) = live_cells(snap, nodes) else {
                return false;
            };
            let cell = cells.iter().find(|d| d.cell.fine).unwrap_or(&cells[0]).cell;
            camera.target =
                super::picking::transform_point(model, cell.min_mm.map(|v| v + 0.5 * cell.size_mm));
            cell.size_mm
        }
        VoxelDisplay::Reconstructed => {
            let Some((cells, model)) = result_cells(snap, nodes) else {
                return false;
            };
            let cell = cells.iter().find(|v| v.fine).unwrap_or(&cells[0]);
            camera.target =
                super::picking::transform_point(model, cell.min_mm.map(|v| v + 0.5 * cell.size_mm));
            cell.size_mm
        }
    };
    camera.distance = (size * 5.0).max(0.05);
    camera.near = (camera.distance * 0.08).clamp(0.004, 1.0);
    true
}

pub(super) fn draw(
    painter: &Painter,
    camera: &OrbitCamera,
    rect: Rect,
    display: VoxelDisplay,
    snap: &AppStateSnapshot,
    nodes: &[(&SceneNode, Model)],
) {
    let reference;
    let mut diagnostics = None;
    let data = match display {
        VoxelDisplay::Off => return,
        VoxelDisplay::Reference => {
            reference = reference_cells(snap.mesh_resolution, camera.target);
            (!reference.is_empty()).then_some((reference.as_slice(), identity_mat4()))
        }
        VoxelDisplay::Live => {
            if let Some((sample, model)) = live_cells(snap, nodes) {
                diagnostics = Some(sample);
                reference = sample.iter().map(|d| d.cell).collect::<Vec<_>>();
                Some((reference.as_slice(), model))
            } else {
                None
            }
        }
        VoxelDisplay::Reconstructed => result_cells(snap, nodes),
    };
    let text_pos = rect.right_top() + vec2(-12.0, 12.0);
    let font = FontId::monospace(11.0);
    let Some((cells, model)) = data else {
        let msg = if display == VoxelDisplay::Reference {
            "Keine gültigen Voxelstufen"
        } else if display == VoxelDisplay::Live {
            "Keine sichtbaren Live-Zellen"
        } else {
            "Keine Ergebniszellen für dieses Netz"
        };
        painter.text(text_pos, Align2::RIGHT_TOP, msg, font, Color32::LIGHT_GRAY);
        return;
    };
    let vp = mat4_mul(
        camera.view_proj(rect.width() / rect.height().max(1.0)),
        model,
    );
    let project = |[x, y, z]: [f32; 3]| {
        let [x, y, z, w] = mat4_mul_vec4(vp, [x, y, z, 1.0]);
        (w > 1e-5 && (0.0..=w).contains(&z))
            .then(|| {
                Pos2::new(
                    rect.left() + (x / w + 1.0) * 0.5 * rect.width(),
                    rect.top() + (1.0 - y / w) * 0.5 * rect.height(),
                )
            })
            .filter(|p| p.x.is_finite() && p.y.is_finite())
    };
    let pointer = painter
        .ctx()
        .pointer_hover_pos()
        .filter(|p| rect.contains(*p));
    let mut nearest = None;
    let mut distance = 12.0;
    for (index, &cell) in cells.iter().enumerate() {
        if let (Some(sample), Some(pointer)) = (diagnostics, pointer)
            && let Some(center) = project(cell.min_mm.map(|v| v + 0.5 * cell.size_mm))
            && center.distance(pointer) < distance
        {
            distance = center.distance(pointer);
            nearest = Some((center, sample[index]));
        }
        let points = corners(cell).map(project);
        let color = if cell.fine {
            Color32::from_rgb(70, 235, 222)
        } else {
            Color32::from_rgb(255, 192, 89)
        };
        for (i, start) in points.iter().enumerate() {
            for axis in [1, 2, 4] {
                if i & axis == 0
                    && let (Some(a), Some(b)) = (*start, points[i | axis])
                {
                    painter.line_segment([a, b], Stroke::new(1.0, color));
                }
            }
        }
    }
    if let Some((center, d)) = nearest {
        painter.circle_stroke(center, 4., Stroke::new(2., Color32::WHITE));
        let sigma = d
            .sigma_mm
            .map_or_else(|| "unbekannt".to_owned(), |v| format!("{v:.4} mm"));
        let label = format!(
            "Voxel {:.3} mm · {} Frames\nKomplexität {:.3} · σ {}\nGrund: {}",
            d.cell.size_mm, d.frames, d.complexity, sigma, d.reason
        );
        let galley = painter.layout_no_wrap(label, font.clone(), Color32::WHITE);
        let origin = text_pos + vec2(-galley.size().x, 20.);
        painter.rect_filled(
            Rect::from_min_size(origin, galley.size()).expand(4.),
            3.,
            Color32::from_black_alpha(220),
        );
        painter.galley(origin, galley, Color32::WHITE);
    }
    let kind = if display == VoxelDisplay::Live {
        "Live · Stichprobe"
    } else if display == VoxelDisplay::Reference {
        "Größenvorschau"
    } else {
        "Ergebniszellen · Stichprobe"
    };
    let mut legend = String::from(kind);
    for fine in [false, true] {
        if let Some(cell) = cells.iter().find(|v| v.fine == fine) {
            let color = if fine { "Türkis" } else { "Gold" };
            legend.push_str(&format!(" · {color} {:.3} mm", cell.size_mm));
        }
    }
    painter.text(text_pos, Align2::RIGHT_TOP, legend, font, Color32::WHITE);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn live_voxels_project_real_cells_and_show_local_evidence_only_for_current_project() {
        let mut snap = AppStateSnapshot::default();
        let node = SceneNode {
            id: scan_api::SceneNodeId(8),
            name: "Live".into(),
            kind: scan_api::SceneNodeKind::PointCloud,
            visible: true,
            locked: false,
            vertex_count: 1,
            triangle_count: 0,
            bounds_mm: [[0.; 3]; 2],
            transform: identity_mat4(),
        };
        let mut model = identity_mat4();
        model[3][0] = 10.;
        let nodes = [(&node, model)];
        let diagnostic = scan_api::LiveVoxelDiagnostic {
            cell: VoxelDisplayCell {
                min_mm: [2.; 3],
                size_mm: 0.25,
                fine: true,
            },
            complexity: 0.321,
            sigma_mm: None,
            frames: 7,
            reason: "confirmed edge",
        };
        snap.device.live_voxels = Some(scan_api::LiveVoxelPreview {
            project_epoch: snap.project_epoch,
            node: node.id,
            cells: vec![diagnostic].into(),
        });
        let mut camera = OrbitCamera::default();
        assert!(focus(&mut camera, VoxelDisplay::Live, &snap, &nodes));
        assert_eq!(camera.target, [12.125, 2.125, 2.125]);
        let rect = Rect::from_min_size(Pos2::ZERO, vec2(640., 480.));
        let mut rendered = egui::Context::default().run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events: vec![egui::Event::PointerMoved(rect.center())],
                ..Default::default()
            },
            |ui| {
                draw(
                    ui.painter(),
                    &camera,
                    rect,
                    VoxelDisplay::Live,
                    &snap,
                    &nodes,
                )
            },
        );
        rendered.textures_delta.clear();
        let mut text = String::new();
        let mut edges = 0;
        for shape in rendered.shapes {
            match shape.shape {
                egui::Shape::LineSegment { .. } => edges += 1,
                egui::Shape::Text(t) => text.push_str(t.galley.text()),
                _ => {}
            }
        }
        assert_eq!(edges, 12);
        for expected in [
            "0.250 mm",
            "0.321",
            "unbekannt",
            "7 Frames",
            "confirmed edge",
        ] {
            assert!(text.contains(expected), "{text}");
        }
        snap.project_epoch += 1;
        assert!(!focus(&mut camera, VoxelDisplay::Live, &snap, &nodes));
    }

    #[test]
    fn viewport_projects_twelve_edges_per_reference_cube() {
        let snap = AppStateSnapshot {
            mesh_resolution: ResolutionMode::Adaptive {
                min_mm: 0.2,
                max_mm: 0.5,
            },
            ..Default::default()
        };
        let mut camera = OrbitCamera::default();
        assert!(focus(&mut camera, VoxelDisplay::Reference, &snap, &[]));
        let context = egui::Context::default();
        let rect = Rect::from_min_size(Pos2::ZERO, vec2(640.0, 480.0));
        let mut rendered = context.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            },
            |ui| {
                draw(
                    ui.painter(),
                    &camera,
                    rect,
                    VoxelDisplay::Reference,
                    &snap,
                    &[],
                );
            },
        );
        rendered.textures_delta.clear();
        let edges = rendered
            .shapes
            .iter()
            .filter(|s| matches!(s.shape, egui::Shape::LineSegment { .. }))
            .count();
        assert_eq!(edges, 24);
    }

    #[test]
    fn reference_edges_are_metric_and_respect_effective_adaptive_levels() {
        let mode = ResolutionMode::Adaptive {
            min_mm: 0.2,
            max_mm: 0.5,
        };
        let cells = reference_cells(mode, [12.0, -4.0, 8.0]);
        assert_eq!(
            cells.iter().map(|c| c.size_mm).collect::<Vec<_>>(),
            [0.5, 0.25]
        );
        for cell in cells {
            let cube = corners(cell);
            for axis in 0..3 {
                assert!((cube[1 << axis][axis] - cube[0][axis] - cell.size_mm).abs() < 1e-6);
            }
        }
        assert!(
            reference_cells(
                ResolutionMode::Adaptive {
                    min_mm: 0.3,
                    max_mm: 0.5
                },
                [0.0; 3]
            )
            .is_empty()
        );
    }
}
