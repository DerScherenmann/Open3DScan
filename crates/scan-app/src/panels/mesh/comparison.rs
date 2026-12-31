//! Read-only Studio comparison. The pickers are independent of active node and visibility.
use super::{SceneNodeKind, tr};
use crate::ui_kit::fields;
use crate::{app::capture_active, theme::*, ui_kit::primary_button};
use scan_api::{AppStateSnapshot, MeshBuffer, SceneNodeId};
use scan_compute::mesh_compare::{Class, Comparison, Sample, compare};
use std::sync::mpsc::{self, Receiver, TryRecvError};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct Source {
    id: SceneNodeId,
    revision: u64,
    recipe_version: Option<u64>,
    transform: [[u32; 4]; 4],
    // Undo or preview swaps may reuse a revision. The worker retains the same
    // Arc for unchanged snapshots. Addresses are identity only, never dereferenced.
    storage: [usize; 3],
    vertices: usize,
    triangles: usize,
    quads: usize,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct Key {
    epoch: u64,
    sources: [Source; 2],
    radius: u32,
}

// ScannerBackend lends buffers for one frame only. Snapshot just the topology
// and positions on explicit dispatch; never copy textures, normals or colors.
fn geometry(m: &MeshBuffer) -> MeshBuffer {
    MeshBuffer {
        positions: m.positions.clone(),
        indices: m.indices.clone(),
        quad_indices: m.quad_indices.clone(),
        ..Default::default()
    }
}

type Outcome = Result<Comparison, &'static str>;
#[derive(Default)]
struct Job {
    key: Option<Key>,
    pending: Option<Receiver<Outcome>>,
    result: Option<Outcome>,
}
impl Job {
    fn poll(&mut self, current: Option<Key>) {
        if self.key != current {
            self.key = None;
            self.result = None;
        }
        if let Some(rx) = &self.pending {
            let answer = match rx.try_recv() {
                Ok(out) => out,
                Err(TryRecvError::Disconnected) => Err("worker stopped"),
                Err(TryRecvError::Empty) => return,
            };
            self.pending = None;
            if self.key.is_some() {
                self.result = Some(answer);
            }
        }
    }
    fn start(&mut self, ctx: egui::Context, key: Key, meshes: [&MeshBuffer; 2]) {
        let [a, b] = meshes.map(geometry);
        let [ma, mb] = key
            .sources
            .map(|source| source.transform.map(|row| row.map(f32::from_bits)));
        let (tx, rx) = mpsc::channel();
        self.key = Some(key);
        self.result = None;
        if std::thread::Builder::new()
            .name("mesh-compare".into())
            .spawn(move || {
                let _ = tx.send(compare(&a, ma, &b, mb, f32::from_bits(key.radius)));
                ctx.request_repaint();
            })
            .is_ok()
        {
            self.pending = Some(rx);
        } else {
            self.result = Some(Err("worker unavailable"));
        }
    }
}
type Pick = Option<(u64, SceneNodeId)>;

pub(crate) struct Editor {
    job: Job,
    aligned: Option<(u64, [Source; 2])>,
    view: View,
    picks: [Pick; 2],
    radius: f32,
}
impl Default for Editor {
    fn default() -> Self {
        Self {
            job: Default::default(),
            aligned: None,
            view: Default::default(),
            picks: [None; 2],
            radius: 0.25,
        }
    }
}
impl Editor {
    pub(crate) fn ui<'a>(
        &mut self,
        ui: &mut egui::Ui,
        s: &AppStateSnapshot,
        mesh: impl Fn(SceneNodeId) -> Option<&'a MeshBuffer>,
        de: bool,
    ) {
        fields::step(ui, tr(de, "Netzvergleich", "Mesh comparison"), |ui| {
            ui.label(tr(
                de,
                "Zwei bereits ausgerichtete Netze wählen. Beide bleiben unverändert.",
                "Choose two already aligned meshes. Neither mesh will be changed.",
            ));
            let nodes = s
                .scene
                .iter()
                .filter(|n| n.kind == SceneNodeKind::Mesh && n.triangle_count > 0);
            for (pick, (id, label)) in self.picks.iter_mut().zip([
                ("reference", tr(de, "A · Referenz", "A · Reference")),
                ("candidate", tr(de, "B · Kandidat", "B · Candidate")),
            ]) {
                ui.label(label);
                fields::object_picker(
                    ui,
                    id,
                    pick,
                    tr(de, "Netz wählen …", "Choose mesh …"),
                    s.project_epoch,
                    nodes.clone(),
                );
            }
            ui.horizontal_wrapped(|ui| {
                ui.label(tr(de, "Suchradius", "Search radius"));
                fields::number(ui, &mut self.radius, 0.05..=2.0, 0.01, " mm");
            });
            let inputs = self.inputs(s, mesh, de);
            let key = inputs.as_ref().ok().map(|(key, _)| *key);
            let pair = key.map(|k| (k.epoch, k.sources));
            let mut confirmed = pair.is_some() && self.aligned == pair;
            ui.push_id(pair, |ui| {
                ui.add_enabled(
                    pair.is_some(),
                    egui::Checkbox::new(
                        &mut confirmed,
                        tr(de, "Netze sind ausgerichtet", "Meshes are aligned"),
                    ),
                );
            });
            self.aligned = pair.filter(|_| confirmed);
            let key = key.filter(|_| confirmed);
            self.job.poll(key);
            let busy = self.job.pending.is_some();
            ui.small(tr(
                de,
                "Flächenstichproben in beide Richtungen mit Selbstprüfung. Kein Genauigkeitsnachweis.",
                "Area samples in both directions with a self-check. Not a measure of accuracy.",
            ));
            let clicked = ui
                .push_id(key, |ui| {
                    primary_button(
                        ui,
                        tr(de, "Netze vergleichen", "Compare meshes"),
                        !busy && key.is_some(),
                    )
                    .clicked()
                })
                .inner;
            if let Err(reason) = inputs {
                fields::validation(ui, reason);
            }
            if clicked
                && !busy
                && confirmed
                && let Ok((key, meshes)) = inputs
            {
                self.job.start(ui.ctx().clone(), key, meshes);
                self.view = Default::default();
            }
            if self.job.pending.is_some() {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(tr(de, "Vergleich läuft …", "Comparing …"));
                });
                ui.ctx()
                    .request_repaint_after(std::time::Duration::from_millis(150));
            }
            match &self.job.result {
                Some(Ok(c)) => {
                    if ui
                        .button(tr(de, "Stichproben anzeigen", "Show samples"))
                        .clicked()
                    {
                        self.view.open = true;
                    }
                    if let Some(k) = key {
                        let names = k.sources.map(|src| {
                            s.scene
                                .iter()
                                .find(|n| n.id == src.id)
                                .unwrap()
                                .name
                                .as_str()
                        });
                        self.view.show(ui.ctx(), c, names, self.radius, de);
                    }
                }
                Some(Err(_)) => fields::validation(
                    ui,
                    tr(
                        de,
                        "Vergleich fehlgeschlagen. Netzflächen und Transformationen prüfen.",
                        "Comparison failed. Check mesh faces and transforms.",
                    ),
                ),
                None => {}
            }
        });
    }
    pub(crate) fn close(&mut self) {
        self.picks = [None; 2];
        self.aligned = None;
        // Drain an obsolete worker before allowing another large snapshot.
        self.job.poll(None);
        self.view = Default::default();
    }
    fn inputs<'a>(
        &self,
        s: &AppStateSnapshot,
        mesh: impl Fn(SceneNodeId) -> Option<&'a MeshBuffer>,
        de: bool,
    ) -> Result<(Key, [&'a MeshBuffer; 2]), &'static str> {
        if capture_active(s) || s.active_job.is_some() {
            return Err(tr(
                de,
                "Aufnahme oder Auftrag zuerst beenden.",
                "Finish capture or the current job first.",
            ));
        }
        if !(0.05..=2.).contains(&self.radius) {
            return Err(tr(
                de,
                "Suchradius: 0,05 bis 2 mm",
                "Search radius: 0.05 to 2 mm",
            ));
        }
        let invalid = tr(
            de,
            "Zwei verschiedene Netze wählen.",
            "Choose two different meshes.",
        );
        let [Some(a), Some(b)] = self.picks else {
            return Err(invalid);
        };
        if a == b || a.0 != s.project_epoch || b.0 != s.project_epoch {
            return Err(invalid);
        }
        let source = |id| {
            let n = s
                .scene
                .iter()
                .find(|n| n.id == id && n.kind == SceneNodeKind::Mesh && n.triangle_count > 0)
                .ok_or(invalid)?;
            let m = mesh(id).ok_or(tr(
                de,
                "Netzdaten nicht verfügbar.",
                "Mesh data unavailable.",
            ))?;
            Ok((
                Source {
                    id,
                    revision: m.revision,
                    recipe_version: s
                        .parametric
                        .iter()
                        .find(|step| step.target == id)
                        .map(|step| step.version),
                    transform: n.transform.map(|row| row.map(f32::to_bits)),
                    storage: [
                        m.positions.as_ptr() as usize,
                        m.indices.as_ptr() as usize,
                        m.quad_indices.as_ref().map_or(0, |q| q.as_ptr() as usize),
                    ],
                    vertices: m.positions.len(),
                    triangles: m.indices.len(),
                    quads: m.quad_indices.as_ref().map_or(0, Vec::len),
                },
                m,
            ))
        };
        let (left, x) = source(a.1)?;
        let (right, y) = source(b.1)?;
        Ok((
            Key {
                epoch: s.project_epoch,
                sources: [left, right],
                radius: self.radius.to_bits(),
            },
            [x, y],
        ))
    }
}

struct View {
    open: bool,
    reverse: bool,
    yaw: f32,
    pitch: f32,
    zoom: f32,
}
impl Default for View {
    fn default() -> Self {
        Self {
            open: true,
            reverse: false,
            yaw: 0.35,
            pitch: -0.45,
            zoom: 1.,
        }
    }
}
fn color(class: Class) -> egui::Color32 {
    match class {
        Class::Match => STATUS_GREEN,
        Class::Nearby => ACCENT_CYAN,
        Class::Missing => STATUS_RED,
        Class::Angle => STATUS_YELLOW,
        Class::Multiple => STATUS_BLUE,
        Class::SourceUnclear => TEXT_PRIMARY,
    }
}
impl View {
    fn show(
        &mut self,
        ctx: &egui::Context,
        c: &Comparison,
        names: [&str; 2],
        radius: f32,
        de: bool,
    ) {
        let mut open = self.open;
        egui::Window::new(tr(
            de,
            "Netzvergleich · Stichproben",
            "Mesh comparison · Samples",
        ))
        .id(egui::Id::unique("studio.compare.samples"))
        .open(&mut open)
        .resizable(true)
        .default_size([560., 475.])
        .min_size([330., 330.])
        .show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.selectable_value(&mut self.reverse, false, "A → B");
                ui.selectable_value(&mut self.reverse, true, "B → A");
                if ui.button(tr(de, "Einpassen", "Fit")).clicked() {
                    *self = Self {
                        reverse: self.reverse,
                        ..Default::default()
                    };
                }
                ui.label(format!(
                    "{}: {radius:.2} mm",
                    tr(de, "Suchradius", "Search radius")
                ));
            });
            let [a, b] = if self.reverse {
                [names[1], names[0]]
            } else {
                names
            };
            let title = format!("{a} → {b}");
            ui.add(egui::Label::new(&title).truncate())
                .on_hover_text(title);
            let samples = if self.reverse { &c.reverse } else { &c.forward };
            ui.label(format!(
                "{} {}",
                samples.len(),
                tr(
                    de,
                    "Flächenstichproben · keine Genauigkeitsprüfung",
                    "area samples · not an accuracy test"
                )
            ));
            ui.horizontal_wrapped(|ui| {
                for (class, label) in [
                    (Class::Match, tr(de, "Normalschnitt", "Normal hit")),
                    (Class::Nearby, tr(de, "Nur Nähe", "Nearby only")),
                    (Class::Missing, tr(de, "Nichts im Radius", "None in radius")),
                    (
                        Class::Angle,
                        tr(de, "Andere Orientierung", "Other orientation"),
                    ),
                    (Class::Multiple, tr(de, "Mehrere Lagen", "Multiple layers")),
                    (
                        Class::SourceUnclear,
                        tr(de, "Quelle unklar", "Source unclear"),
                    ),
                ] {
                    let count = samples.iter().filter(|s| s.class == class).count();
                    ui.colored_label(color(class), format!("{label}: {count}"));
                }
            });
            ui.small(tr(
                de,
                "Quelle unklar = Selbstprüfung mehrdeutig, keine Änderung ableitbar.",
                "Source unclear = ambiguous self-check, not evidence of change.",
            ));
            ui.small(tr(
                de,
                "Ziehen: drehen · Mausrad: zoomen",
                "Drag to rotate · Scroll to zoom",
            ));
            self.plot(ui, c, samples);
        });
        self.open = open;
    }
    fn plot(&mut self, ui: &mut egui::Ui, c: &Comparison, samples: &[Sample]) {
        let (rect, response) = ui.allocate_exact_size(
            ui.available_size().max(egui::vec2(100., 100.)),
            egui::Sense::drag(),
        );
        let delta = response.drag_delta();
        self.yaw += delta.x * 0.01;
        self.pitch += delta.y * 0.01;
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            self.zoom = (self.zoom * (scroll * 0.005).exp()).clamp(0.25, 24.);
        }
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 4., CANVAS_BG);
        // Both directions use the same world centre and scale; switching does not refit.
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        for p in c.forward.iter().chain(&c.reverse) {
            for i in 0..3 {
                min[i] = min[i].min(p.position[i]);
                max[i] = max[i].max(p.position[i]);
            }
        }
        let center: [f32; 3] = std::array::from_fn(|i| min[i] * 0.5 + max[i] * 0.5);
        let span = (0..3)
            .map(|i| (max[i] - min[i]).powi(2))
            .sum::<f32>()
            .sqrt()
            .max(0.001);
        let scale = self.zoom * 0.94 * rect.width().min(rect.height()) / span;
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        let mut points: Vec<_> = samples
            .iter()
            .map(|sample| {
                let [x, y, z]: [f32; 3] = std::array::from_fn(|i| sample.position[i] - center[i]);
                let u = cy * x + sy * z;
                let w = cy * z - sy * x;
                let v = cp * y - sp * w;
                (
                    sp * y + cp * w,
                    rect.center() + egui::vec2(u, -v) * scale,
                    color(sample.class),
                )
            })
            .collect();
        points.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        for (_, pos, tint) in points {
            if rect.contains(pos) {
                painter.circle_filled(pos, 2.2, tint);
            }
        }
    }
}

#[cfg(test)]
mod tests;
