//! Read-only Scan diagnostics. Never cache a history beyond its device snapshot.
use super::{STATUS_GREEN, ScanSessionState, section_title, tr};
use scan_api::{DeviceStatus, IdleTemperature};

pub(super) fn show(ui: &mut egui::Ui, dev: &DeviceStatus, de: bool) {
    section_title(ui, "Raptor");
    let speed = match dev.usb_speed_mbps.as_str() {
        "" | "—" => "—".to_owned(),
        value => format!("{value} Mbit/s"),
    };
    let fw = if dev.firmware_version.is_empty() {
        "—"
    } else {
        &dev.firmware_version
    };
    ui.small(format!("USB {speed} · Firmware {fw}"));
    ui.small(format!("{:.1} FPS", dev.fps));
    let history = dev
        .idle_temperatures
        .as_deref()
        .filter(|_| dev.quiet_fan && dev.session_state == ScanSessionState::Ready);
    let mode = if history.is_some() {
        tr(de, "Leise (überwacht)", "Quiet (monitored)")
    } else if dev.quiet_fan {
        tr(de, "Unbestätigt", "Unconfirmed")
    } else {
        tr(de, "Nicht überwacht", "Not monitored")
    };
    ui.small(format!("{}: {mode}", tr(de, "Lüftermodus", "Fan mode")));
    if let Some(samples) = history {
        if samples.is_empty() {
            ui.small(tr(
                de,
                "Warte auf Temperaturwerte …",
                "Waiting for temperatures …",
            ));
        } else {
            curves(ui, samples, de);
        }
    } else {
        ui.small(tr(
            de,
            "Temperaturen nur im überwachten Leerlauf",
            "Temperatures only during monitored idle",
        ));
    }
}

fn curves(ui: &mut egui::Ui, samples: &[IdleTemperature], de: bool) {
    let last = samples.last().unwrap();
    let start = samples[0].at;
    let seconds = last.at.duration_since(start).as_secs_f32();
    let (low, high) = samples
        .iter()
        .flat_map(|s| s.slots_c)
        .filter(|&v| v > 0.)
        .fold((f32::INFINITY, 0_f32), |(lo, hi), v| (lo.min(v), hi.max(v)));
    let low = low.floor();
    let high = high.ceil().max(low + 1.);
    ui.small(format!(
        "{} · {low:.0}–{high:.0} °C · {seconds:.0} s",
        tr(de, "Kanäle", "Channels")
    ));
    for (slot, &value) in last.slots_c.iter().enumerate() {
        if !samples.iter().any(|s| s.slots_c[slot] > 0.) {
            continue;
        }
        ui.horizontal(|ui| {
            let label = if value > 0. {
                format!("{value:.1} °C")
            } else {
                "—".into()
            };
            ui.add_sized(
                [92., 18.],
                egui::Label::new(
                    egui::RichText::new(format!("#{slot}  {label}"))
                        .monospace()
                        .small(),
                ),
            );
            let (rect, _) =
                ui.allocate_exact_size(egui::vec2(ui.available_width(), 18.), egui::Sense::hover());
            let rect = rect.shrink(2.);
            let mut previous = None;
            for sample in samples {
                let v = sample.slots_c[slot];
                if v == 0. {
                    previous = None;
                    continue;
                }
                let x = sample.at.duration_since(start).as_secs_f32() / seconds.max(0.001);
                let y = (v - low) / (high - low);
                let point = egui::pos2(
                    rect.left() + x * rect.width(),
                    rect.bottom() - y * rect.height(),
                );
                if let Some(p) = previous {
                    ui.painter().line_segment([p, point], (1.5, STATUS_GREEN));
                } else {
                    ui.painter().circle_filled(point, 1.8, STATUS_GREEN);
                }
                previous = Some(point);
            }
        });
    }
}

#[test]
fn raptor_diagnostics_render_only_reporting_idle_slots_in_both_languages() {
    let now = std::time::Instant::now();
    let mut dev = DeviceStatus {
        connected: true,
        quiet_fan: true,
        session_state: ScanSessionState::Ready,
        usb_speed_mbps: "5000".into(),
        firmware_version: "1.5.9".into(),
        fps: 12.5,
        ..Default::default()
    };
    let ctx = egui::Context::default();
    for (de, label) in [(true, "Lüftermodus"), (false, "Fan mode")] {
        dev.idle_temperatures = Some(std::sync::Arc::new(vec![
            IdleTemperature {
                at: now,
                slots_c: [32., 33., 34., 35., 36., 37., 0., 0., 38., 0.],
            },
            IdleTemperature {
                at: now + std::time::Duration::from_secs(2),
                slots_c: [33., 34., 35., 36., 37., 38., 0., 0., 39., 0.],
            },
        ]));
        for visible in [true, false] {
            if !visible {
                dev.idle_temperatures = None;
            }
            let mut output = ctx.run_ui(Default::default(), |ui| show(ui, &dev, de));
            output.textures_delta.clear();
            let labels: Vec<_> = output
                .shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) => Some(t.galley.text()),
                    _ => None,
                })
                .collect();
            assert!(labels.contains(&"USB 5000 Mbit/s · Firmware 1.5.9"));
            assert!(labels.contains(&"12.5 FPS"));
            assert!(labels.iter().any(|l| l.starts_with(label)));
            assert_eq!(labels.contains(&"#8  39.0 °C"), visible);
            let expected = if visible { 7 } else { 0 };
            assert_eq!(
                labels.iter().filter(|l| l.starts_with('#')).count(),
                expected
            );
            assert_eq!(
                output
                    .shapes
                    .iter()
                    .filter(|s| matches!(s.shape, egui::Shape::LineSegment { .. }))
                    .count(),
                expected
            );
        }
    }
}
