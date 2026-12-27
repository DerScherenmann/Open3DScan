//! Offline comparison. Never set the process-wide live compute choice here.
use scan_compute::{
    ComputeContext, OrbitCamera, PointCloudBuffer, RenderItem, ShadingMode, ViewportRenderer,
    compute::{CpuStripeExtractor, StripeExtractor, VulkanStripeExtractor},
    gpu::{DeviceChoice, DeviceInfo},
    identity_mat4,
};
use std::{
    sync::{Arc, mpsc},
    time::{Duration, Instant},
};

fn median(mut step: impl FnMut() -> Result<(), String>) -> Result<f64, String> {
    for _ in 0..5 {
        step()?;
    }
    let mut times = [0.; 21];
    for t in &mut times {
        let start = Instant::now();
        step()?;
        *t = start.elapsed().as_secs_f64() * 1000.;
    }
    times.sort_by(f64::total_cmp);
    Ok(times[times.len() / 2])
}
fn stripe_ms(ext: &dyn StripeExtractor) -> Result<f64, String> {
    let mut pair = [vec![5u8; 1920 * 1200], vec![5u8; 1920 * 1200]];
    for (eye, image) in pair.iter_mut().enumerate() {
        for (y, row) in image.chunks_exact_mut(1920).enumerate() {
            for i in 0..7 {
                let x = 160 + i * 245 + y / 16 - eye * 54;
                row[x - 2..=x + 2].copy_from_slice(&[50, 130, 220, 130, 50]);
            }
        }
    }
    let cfg = Default::default();
    let extract = || ext.extract_stereo(&pair[0], &pair[1], 1920, 1200, &cfg);
    for (eye, rows) in extract()?.iter().enumerate() {
        if rows.len() != 300
            || rows.iter().enumerate().any(|(r, line)| {
                line.len() != 7
                    || line.iter().enumerate().any(|(i, p)| {
                        let x = (160 + i * 245 + r / 4 - eye * 54) as f64;
                        p.row != r as u32 * 4
                            || !p.subpixel_col.is_finite()
                            || (p.subpixel_col - x).abs() > 0.6
                    })
            })
        {
            return Err("Stereo peak validation failed".into());
        }
    }
    median(|| {
        std::hint::black_box(extract()?);
        Ok(())
    })
}
fn best(times: &[Option<f64>]) -> Option<usize> {
    times
        .iter()
        .enumerate()
        .filter_map(|(i, t)| t.filter(|v| v.is_finite() && *v > 0.).map(|v| (i, v)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, _)| i)
}

#[derive(Debug)]
struct Row {
    card: DeviceInfo,
    ms: [Option<f64>; 3],
    error: Option<String>,
}
fn measure(card: DeviceInfo) -> Row {
    let mut row = Row {
        card,
        ms: [None; 3],
        error: None,
    };
    let result =
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| -> Result<(), String> {
            if row.card.choice == DeviceChoice::Cpu {
                row.ms[0] = Some(stripe_ms(&CpuStripeExtractor)?);
                return Ok(());
            }
            let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
                backends: wgpu::Backends::VULKAN,
                ..wgpu::InstanceDescriptor::new_without_display_handle()
            });
            let adapter = pollster::block_on(instance.enumerate_adapters(wgpu::Backends::VULKAN))
                .into_iter()
                .find(|a| {
                    let i = a.get_info();
                    matches!(
                        i.device_type,
                        wgpu::DeviceType::IntegratedGpu | wgpu::DeviceType::DiscreteGpu
                    ) && row.card.choice
                        == DeviceChoice::Adapter {
                            vendor: i.vendor,
                            device: i.device,
                        }
                })
                .ok_or("Adapter unavailable")?;
            let (d, q) = pollster::block_on(adapter.request_device(&Default::default()))
                .map_err(|e| e.to_string())?;
            let ext = VulkanStripeExtractor::new(Arc::new(ComputeContext::from_device(
                d.clone(),
                q.clone(),
            )));
            match stripe_ms(&ext) {
                Ok(ms) => row.ms[0] = Some(ms),
                Err(e) => row.error = Some(e),
            }
            let mut renderer = ViewportRenderer::new(&d, 1280, 720);
            let item = RenderItem {
                id: scan_api::SceneNodeId(1),
                transform: identity_mat4(),
                is_mesh: false,
            };
            let cloud = PointCloudBuffer {
                positions: (0..250000)
                    .map(|i| {
                        let x = (i % 500) as f32 * 0.36 - 90.;
                        let y = (i / 500) as f32 * 0.36 - 90.;
                        [x, y, (x * 0.05).sin() * 15.]
                    })
                    .collect(),
                point_spacing_mm: 0.36,
                ..Default::default()
            };
            renderer.sync_point_cloud(&d, &q, item.id, &cloud);
            for (i, size) in [3., 2.].into_iter().enumerate() {
                renderer.point_size_px = size;
                row.ms[i + 1] = Some(median(|| {
                    renderer.render(
                        &d,
                        &q,
                        &OrbitCamera::default(),
                        &[item],
                        ShadingMode::Solid,
                        false,
                    );
                    d.poll(wgpu::PollType::Wait {
                        submission_index: None,
                        timeout: Some(Duration::from_secs(3)),
                    })
                    .map_err(|e| e.to_string())?;
                    Ok(())
                })?);
            }
            Ok(())
        }));
    finish_measurement(
        row,
        result.unwrap_or_else(|_| Err("Device test failed".into())),
    )
}

fn finish_measurement(mut row: Row, result: Result<(), String>) -> Row {
    if let Err(e) = result {
        row.error = Some(e);
    }
    row
}
fn run(cards: Vec<DeviceInfo>) -> Vec<Row> {
    std::iter::once(DeviceInfo {
        choice: DeviceChoice::Cpu,
        name: "CPU".into(),
        driver: String::new(),
    })
    .chain(cards)
    .map(measure)
    .collect()
}

#[derive(Default)]
pub struct QuickTest {
    pending: Option<mpsc::Receiver<Vec<Row>>>,
    rows: Vec<Row>,
    failed: bool,
    memory: Option<scan_api::memory::MemoryReading>,
}
impl QuickTest {
    fn start(&mut self, cards: Vec<DeviceInfo>) {
        let (tx, rx) = mpsc::channel();
        self.rows.clear();
        self.failed = false;
        self.memory = scan_api::memory::MemoryReading::read();
        self.pending = Some(rx);
        std::thread::spawn(move || {
            let _ = tx.send(run(cards));
        });
    }
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        cards: &[DeviceInfo],
        snap: &scan_api::AppStateSnapshot,
        draft: &mut crate::preferences::Preferences,
        de: bool,
    ) {
        let t = |a: &'static str, b: &'static str| if de { a } else { b };
        ui.separator();
        if let Some(rx) = &self.pending {
            match rx.try_recv() {
                Ok(rows) => {
                    self.rows = rows;
                    self.pending = None;
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.failed = true;
                    self.pending = None;
                }
                Err(_) => {
                    ui.spinner();
                    ui.label(t(
                        "Vergleiche CPU und Vulkan …",
                        "Comparing CPU and Vulkan …",
                    ));
                    ui.ctx().request_repaint_after(Duration::from_millis(100));
                    return;
                }
            }
        }
        let idle = matches!(
            snap.device.session_state,
            scan_api::ScanSessionState::Ready | scan_api::ScanSessionState::Disconnected
        ) && !snap.recording_raw
            && !snap.device.laser_enabled
            && !snap.device.waiting_for_stereo;
        if ui
            .add_enabled(
                idle,
                egui::Button::new(t("Leistungs-Kurztest starten", "Run quick benchmark")),
            )
            .clicked()
        {
            self.start(cards.to_vec());
            ui.ctx().request_repaint();
            return;
        }
        if !idle {
            ui.small(t(
                "Zuerst Vorschau und Aufnahme beenden.",
                "Stop preview and capture first.",
            ));
        }
        if self.failed {
            ui.label(t("Test abgebrochen", "Test interrupted"));
        }
        ui.small(t("Synthetisch · 7 Laserlinien, Stereo 1920×1200 · 3D: 250.000 Punkte, 720p, Pt 3 / 2. Kein Live- oder SSD-Test.","Synthetic · 7 stripes, stereo 1920×1200 · 3D: 250k points, 720p, Pt 3 / 2. Not a live or SSD test."));
        if self.rows.is_empty() {
            return;
        }
        ui.strong(t(
            "Median in ms · kleiner ist besser",
            "Median ms · lower is better",
        ));
        for r in &self.rows {
            ui.label(&r.card.name);
            let ms = |i: usize| r.ms[i].map_or("–".into(), |v| format!("{v:.2}"));
            ui.monospace(format!(
                "{} {}   Pt 3: {}   Pt 2: {}",
                t("Linien", "Lines"),
                ms(0),
                ms(1),
                ms(2)
            ));
            if let Some(e) = &r.error {
                ui.colored_label(egui::Color32::ORANGE, e);
            }
        }
        let winner = |i: usize| {
            best(&self.rows.iter().map(|r| r.ms[i]).collect::<Vec<_>>()).map(|n| &self.rows[n])
        };
        if let Some(r) = winner(0) {
            ui.label(format!(
                "{}: {}",
                t("Laserlinien", "Laser stripes"),
                r.card.name
            ));
            if ui
                .small_button(t("Für Live-Berechnung vormerken", "Stage for live compute"))
                .clicked()
            {
                draft.compute = r.card.choice.clone();
            }
        }
        if let (Some(a), Some(b)) = (winner(1), winner(2)) {
            let (r, pt) = if b.ms[2].unwrap_or(f64::INFINITY) < 0.95 * a.ms[1].unwrap_or_default() {
                (b, 2)
            } else {
                (a, 3)
            };
            ui.label(format!("3D: {} · Pt {pt}", r.card.name));
            if ui
                .small_button(t("Für 3D vormerken", "Stage for 3D"))
                .clicked()
            {
                draft.render = r.card.choice.clone();
            }
        }
        ui.small(t("Nur Geräte werden vorgemerkt. Speichern und neu starten. Pt 3 bei weniger als 5 % Vorteil für Pt 2. Pt in der 3D-Leiste ändern; kleinere Punkte können Lücken zeigen. Bei knappen Ergebnissen wiederholen.","Device choices only. Save and restart. Prefer Pt 3 if Pt 2 saves less than 5%. Set Pt on the viewport toolbar; smaller points may show gaps. Repeat close results."));
        if let Some(m) = self.memory {
            ui.label(format!(
                "{}: {} MiB · {}: {} MiB",
                t("RAM verfügbar", "RAM available"),
                m.available_mib,
                t(
                    "Auto-Budget (verfügbarer RAM − 20 %)",
                    "Auto budget (available RAM - 20%)"
                ),
                m.budget(None, 20)
            ));
        }
        ui.small(t("Notebook: Bei Rückstau zuerst Scan → Live Fusion → Fix und Speicher → Auto testen. RAW zur Nachbearbeitung behalten. Tracking und Fusion sind nicht mitgemessen.","Laptop: For backlog try Scan → Live Fusion → Fixed and Auto memory first. Keep RAW for replay. Tracking and fusion are not timed."));
    }
}

#[test]
#[ignore = "local Vulkan comparison"]
fn compare_hardware() {
    let cards = scan_compute::gpu::devices();
    let mut panel = QuickTest::default();
    let mut draft = crate::preferences::Preferences::default();
    let original = draft.clone();
    let ctx = egui::Context::default();
    panel.start(cards.clone());
    let deadline = Instant::now() + Duration::from_secs(30);
    while panel.pending.is_some() {
        assert!(Instant::now() < deadline);
        let _ = ctx.run_ui(Default::default(), |ui| {
            panel.show(ui, &cards, &Default::default(), &mut draft, true)
        });
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(draft == original);
    let rows = panel.rows;
    println!("{rows:#?}");
    assert!(
        rows.len() > 1
            && rows.iter().all(|r| r.error.is_none()
                && r.ms[0].is_some()
                && (r.card.choice == DeviceChoice::Cpu || r.ms.iter().all(Option::is_some)))
    )
}

#[test]
fn stereo_control() {
    assert!(stripe_ms(&scan_compute::compute::CpuStripeExtractor).unwrap() > 0.);
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn renderer_error_preserves_completed_timings() {
        let row = Row {
            card: DeviceInfo {
                choice: DeviceChoice::Adapter {
                    vendor: 1,
                    device: 2,
                },
                name: String::new(),
                driver: String::new(),
            },
            ms: [Some(1.5), Some(2.5), None],
            error: None,
        };
        let row = finish_measurement(row, Err("Renderer timeout".into()));
        assert_eq!(row.ms, [Some(1.5), Some(2.5), None]);
        assert_eq!(row.error.as_deref(), Some("Renderer timeout"));
    }

    #[test]
    fn separate_winners_skip_invalid() {
        let times = [Some(1.), Some(2.), None];
        assert_eq!(best(&times), Some(0));
        assert_eq!(best(&[None, Some(3.), Some(1.)]), Some(2));
        assert_eq!(best(&[None, Some(f64::NAN), Some(0.)]), None);
    }
}
