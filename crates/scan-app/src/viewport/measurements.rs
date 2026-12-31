//! Measurement presentation is local to this project view. Never edit scan colors.
use super::picking::{project_to_screen, transform_point};
use crate::{
    icons::Icon,
    interaction::ViewportInteraction,
    theme::{ACCENT_CYAN, TEXT_MUTED},
    ui_kit::icon_button,
};
use egui::{Color32, Context, Painter, Rect, Stroke, Ui};
use scan_api::{AppStateSnapshot, FeatureShape, ScannerBackend, SceneNode};
use scan_compute::OrbitCamera;

#[derive(Debug, Clone, Copy, Hash)]
pub(crate) enum Element {
    Plane(u64),
    Wall(usize),
    Auto(u64, [u8; 32], usize),
}
impl Element {
    fn key(self, epoch: u64) -> egui::Id {
        egui::Id::unique(("fit_visibility", epoch, self))
    }
    fn shown(self, ctx: &Context, epoch: u64) -> bool {
        ctx.data(|d| d.get_temp::<bool>(self.key(epoch)))
            .unwrap_or(!matches!(self, Self::Auto(..)))
    }
    pub(crate) fn row(
        self,
        ui: &mut Ui,
        epoch: u64,
        stale: bool,
        de: bool,
        title: impl Into<String>,
        body: impl FnOnce(&mut Ui),
    ) {
        let key = self.key(epoch);
        let on = !stale && self.shown(ui.ctx(), epoch);
        ui.push_id(key, |ui| {
            let badge = match self {
                Self::Plane(_) => (Icon::DatumPlane, ACCENT_CYAN),
                Self::Wall(_) => (Icon::Cylinder, crate::theme::STATUS_GREEN),
                Self::Auto(..) => (Icon::Focus, crate::theme::STATUS_BLUE),
            };
            let id = ui.make_persistent_id("details");
            crate::panels::scene_tree::feature_row(ui, id, &title.into(), badge, |ui| {
                ui.add_enabled_ui(!stale, |ui| {
                    if icon_button(
                        ui,
                        if on { Icon::Eye } else { Icon::EyeOff },
                        if on { ACCENT_CYAN } else { TEXT_MUTED },
                        match (de, on) {
                            (true, true) => "Messobjekt ausblenden",
                            (true, false) => "Messobjekt einblenden",
                            (false, true) => "Hide measurement",
                            (false, false) => "Show measurement",
                        },
                    )
                    .clicked()
                    {
                        ui.ctx().data_mut(|d| d.insert_temp(key, !on));
                    }
                });
            }, body);
        });
    }
}
fn scale(ctx: &Context, epoch: u64) -> f64 {
    ctx.data(|d| d.get_temp(egui::Id::unique(("fit_scale", epoch))))
        .unwrap_or(0.1)
}
fn color(t: f64) -> Color32 {
    let edge = if t < 0. {
        [65., 151., 255.]
    } else {
        [255., 95., 65.]
    };
    let [r, g, b] = std::array::from_fn(|i| {
        let v = [49., 212., 149.][i];
        (v + (edge[i] - v) * t.abs().min(1.)) as u8
    });
    Color32::from_rgb(r, g, b)
}
pub(crate) fn legend(ui: &mut Ui, epoch: u64, de: bool) {
    let mut limit = scale(ui.ctx(), epoch);
    ui.horizontal_wrapped(|ui| {
        ui.label(if de { "Abweichung ±" } else { "Deviation ±" });
        if crate::ui_kit::fields::number(ui, &mut limit, 0.001..=100., 0.005, " mm") {
            ui.ctx()
                .data_mut(|d| d.insert_temp(egui::Id::unique(("fit_scale", epoch)), limit));
        }
    });
    ui.horizontal_wrapped(|ui|{
        ui.colored_label(color(-1.),if de {"− negativ"} else {"− negative"});
        ui.colored_label(color(0.),"0 · Fit");
        ui.colored_label(color(1.),if de {"+ positiv"} else {"+ positive"});
    }).response.on_hover_text(if de {"Radial zum Zylinder bzw. entlang der Ebenennormale. Farbskala, keine Toleranzprüfung. Cyan: Idealelement."} else {"Radial to the cylinder or along the plane normal. Color scale, not a tolerance check. Cyan: fitted geometry."});
}

type V = [f64; 3];
fn dot(a: V, b: V) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}
fn add(a: V, b: V, k: f64) -> V {
    std::array::from_fn(|i| a[i] + k * b[i])
}
fn cross([a, b, c]: V, [x, y, z]: V) -> V {
    [b * z - c * y, c * x - a * z, a * y - b * x]
}
fn residual(shape: FeatureShape, p: V) -> f64 {
    match shape {
        FeatureShape::Plane { point, normal } => dot(add(p, point, -1.), normal),
        FeatureShape::Cylinder {
            point,
            axis,
            radius,
        } => {
            let d = add(p, point, -1.);
            let radial = add(d, axis, -dot(d, axis));
            dot(radial, radial).sqrt() - radius
        }
    }
}

pub(super) fn draw(
    painter: &Painter,
    rect: Rect,
    camera: &OrbitCamera,
    backend: &dyn ScannerBackend,
    s: &AppStateSnapshot,
    view: &ViewportInteraction,
    nodes: &[(&SceneNode, [[f32; 4]; 4])],
) {
    let ctx = painter.ctx();
    let epoch = s.project_epoch;
    let limit = scale(ctx, epoch);
    if s.datums.is_empty()
        && s.cylinder_measurements.is_empty()
        && s.feature_maps.is_empty()
        && view.surface.seeds.is_empty()
    {
        return;
    }
    // The feature eye is independent of the source eye. Use the viewport's
    // preview matrix when present and the stored transform for hidden scans.
    for node in &s.scene {
        let id = node.id;
        let model = nodes
            .iter()
            .find(|(n, _)| n.id == id)
            .map_or(node.transform, |(_, m)| *m);
        let Some((pts, revision)) = backend
            .point_cloud_buffer(id)
            .map(|c| (&c.positions, c.revision))
            .or_else(|| backend.mesh_buffer(id).map(|m| (&m.positions, m.revision)))
        else {
            continue;
        };
        let project = |p: V| {
            project_to_screen(
                camera,
                rect,
                rect.aspect_ratio(),
                transform_point(model, p.map(|x| x as f32)),
            )
        };
        let point = |shape: FeatureShape, p: V| {
            if let Some(q) = project(p)
                && rect.contains(q)
            {
                painter.circle_filled(q, 2.4, color(residual(shape, p) / limit));
            }
        };
        let line = |a, b| {
            if let (Some(a), Some(b)) = (project(a), project(b)) {
                painter.line_segment([a, b], Stroke::new(1.4, ACCENT_CYAN));
            }
        };
        let draw_fit = |shape: FeatureShape, used: &[u32], length: f64| {
            let (origin, w) = match shape {
                FeatureShape::Plane { point, normal } => (point, normal),
                FeatureShape::Cylinder { point, axis, .. } => (point, axis),
            };
            let u = cross(
                w,
                if w[2].abs() < 0.9 {
                    [0., 0., 1.]
                } else {
                    [0., 1., 0.]
                },
            );
            let u = u.map(|x| x / dot(u, u).sqrt());
            let v = cross(w, u);
            let mut extent = [0.0f64; 2];
            for &i in used.iter().step_by(used.len().div_ceil(5000).max(1)) {
                let Some(p) = pts.get(i as usize) else {
                    continue;
                };
                let p = p.map(f64::from);
                point(shape, p);
                let d = add(p, origin, -1.);
                extent[0] = extent[0].max(dot(d, u).abs());
                extent[1] = extent[1].max(dot(d, v).abs());
            }
            match shape {
                FeatureShape::Cylinder { radius, .. } => {
                    let half = 0.5 * length;
                    line(add(origin, w, -half), add(origin, w, half));
                    for i in 0..48 {
                        let ring = |k, z| {
                            let (sn, cs) = (std::f64::consts::TAU * k as f64 / 48.).sin_cos();
                            add(add(add(origin, w, z), u, radius * cs), v, radius * sn)
                        };
                        for z in [-half, half] {
                            line(ring(i, z), ring(i + 1, z));
                        }
                        if i % 12 == 0 {
                            line(ring(i, -half), ring(i, half));
                        }
                    }
                }
                FeatureShape::Plane { .. } => {
                    let [a, b] = if used.is_empty() { [5., 5.] } else { extent };
                    let corners = [(-a, -b), (a, -b), (a, b), (-a, b)]
                        .map(|(x, y)| add(add(origin, u, x), v, y));
                    for i in 0..4 {
                        line(corners[i], corners[(i + 1) % 4]);
                    }
                    line(origin, add(origin, w, 0.35 * a.max(b)));
                }
            }
        };
        for d in &s.datums {
            if d.node == id && !d.needs_recompute && Element::Plane(d.id.0).shown(ctx, epoch) {
                draw_fit(
                    FeatureShape::Plane {
                        point: d.point,
                        normal: d.normal,
                    },
                    &d.used,
                    0.,
                );
            }
        }
        for (i, r) in s.cylinder_measurements.iter().enumerate() {
            if r.node == id && !r.needs_recompute && Element::Wall(i).shown(ctx, epoch) {
                draw_fit(
                    FeatureShape::Cylinder {
                        point: r.center_mm,
                        axis: r.axis,
                        radius: r.radius_mm,
                    },
                    &r.used,
                    r.length_mm,
                );
            }
        }
        for map in s
            .feature_maps
            .iter()
            .filter(|m| m.source == id && m.labels.len() == pts.len())
        {
            let enabled: Vec<_> = map
                .regions
                .iter()
                .enumerate()
                .map(|(i, f)| {
                    Element::Auto(id.0, map.hash, i)
                        .shown(ctx, epoch)
                        .then_some(f.shape)
                })
                .collect();
            if enabled.iter().any(Option::is_some) {
                for (&p, &label) in pts
                    .iter()
                    .zip(map.labels.iter())
                    .step_by(pts.len().div_ceil(30000).max(1))
                {
                    if let Some(Some(shape)) = enabled.get((label as usize).wrapping_sub(1)) {
                        point(*shape, p.map(f64::from));
                    }
                }
            }
        }
        if node.visible && view.surface.source == Some((epoch, id, revision)) {
            for (i, p) in view.surface.seeds.iter().enumerate() {
                if let Some(q) = project(p.map(f64::from)) {
                    painter.circle_stroke(q, 6., Stroke::new(2., Color32::YELLOW));
                    painter.text(
                        q + egui::vec2(8., 0.),
                        egui::Align2::LEFT_CENTER,
                        i + 1,
                        egui::FontId::proportional(13.),
                        Color32::YELLOW,
                    );
                }
            }
        }
    }
}

#[cfg(test)]
#[test]
fn signed_fit_and_eye_are_per_element_and_project() {
    let shape = FeatureShape::Cylinder {
        point: [2., 1., 3.],
        axis: [0., 0., 1.],
        radius: 5.,
    };
    for x in [-1., 0., 1.] {
        assert_eq!(residual(shape, [7. + x, 1., -30.]), x);
    }
    assert!(
        color(-1.).b() > color(-1.).r()
            && color(0.).g() > color(0.).r()
            && color(1.).r() > color(1.).b()
    );
    let ctx = Context::default();
    let wall = Element::Wall(0);
    ctx.data_mut(|d| d.insert_temp(wall.key(1), false));
    assert!(!wall.shown(&ctx, 1) && wall.shown(&ctx, 2) && Element::Plane(0).shown(&ctx, 1));
}
