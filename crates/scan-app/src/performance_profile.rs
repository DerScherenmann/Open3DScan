//! Hardware preselection and editable preview budget. Changes stay staged until Apply.
mod mesh_rate;
use egui::{RichText, Ui};
use scan_api::preview_profile::{profile, recommend};

pub struct Hardware {
    pub auto: u8,
    threads: usize,
    ram: u64,
    gpu: String,
    mobile: bool,
}
impl Hardware {
    pub fn detect(adapter: Option<&wgpu::AdapterInfo>) -> Self {
        let threads = std::thread::available_parallelism().map_or(0, usize::from);
        let ram = std::fs::read_to_string("/proc/meminfo")
            .ok()
            .and_then(|s| {
                s.lines().find_map(|line| {
                    line.strip_prefix("MemTotal:")?
                        .split_whitespace()
                        .next()?
                        .parse::<u64>()
                        .ok()
                })
            })
            .unwrap_or(0)
            / 1024
            / 1024;
        let mobile = std::fs::read_to_string("/sys/class/dmi/id/chassis_type")
            .is_ok_and(|s| matches!(s.trim(), "8" | "9" | "10" | "14" | "30" | "31" | "32"))
            || std::path::Path::new("/sys/class/power_supply/BAT0").exists();
        let discrete = adapter.is_some_and(|a| a.device_type == wgpu::DeviceType::DiscreteGpu);
        let gpu = adapter.map_or_else(|| "–".into(), |a| a.name.clone());
        Self {
            auto: recommend(threads, ram, discrete, mobile),
            threads,
            ram,
            gpu,
            mobile,
        }
    }
    pub fn apply(&self, choice: u8) {
        scan_backend::set_preview_profile(profile(choice, self.auto));
    }
    pub fn show(&self, ui: &mut Ui, choice: &mut u8, de: bool) {
        let t = |a: &'static str, b: &'static str| if de { a } else { b };
        let name = |n: u8| match n {
            1 => t("Sparsam", "Economy"),
            2 => t("Leicht", "Light"),
            3 => t("Ausgewogen", "Balanced"),
            4 => t("Hoch", "High"),
            _ => t("Maximal", "Maximum"),
        };
        ui.small(format!(
            "{} · {} Threads · {} GiB RAM · {}",
            if self.mobile {
                "Notebook"
            } else {
                t("System", "System")
            },
            self.threads,
            self.ram,
            self.gpu
        ));
        let mut auto = *choice == 0;
        let mut level = profile(*choice, self.auto).level;
        ui.horizontal_wrapped(|ui| {
            if ui
                .checkbox(
                    &mut auto,
                    t("Automatische Vorauswahl", "Automatic preselection"),
                )
                .changed()
            {
                if auto {
                    level = self.auto;
                    *choice = 0;
                } else {
                    *choice = level;
                }
            }
            ui.weak(format!(
                "{}: {} / 5 · {}",
                t("Empfehlung", "Suggested"),
                self.auto,
                name(self.auto)
            ));
        });
        ui.add_space(5.);
        ui.spacing_mut().slider_width = (ui.available_width() - 12.).max(60.);
        if ui
            .add(
                egui::Slider::new(&mut level, 1..=5)
                    .show_value(false)
                    .step_by(1.),
            )
            .changed()
        {
            *choice = level;
        }
        ui.horizontal(|ui| {
            ui.small(t("Weniger Last", "Lower load"));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.small(t("Mehr Details", "More detail"));
            });
        });
        let p = profile(*choice, self.auto);
        ui.add_space(5.);
        egui::Frame::group(ui.style()).inner_margin(10.).show(ui,|ui|{
 ui.set_width(ui.available_width());
 ui.label(RichText::new(format!("{} / 5   {}  ·  {}",p.level,name(p.level),if *choice==0{"Auto"}else{t("Manuell","Manual")})).strong().color(ui.visuals().hyperlink_color));
 ui.add_space(3.);
 ui.label(format!("{}: {} % · {}",t("3D-Auflösung","3D resolution"),p.scale,if p.scale==100{t("nativ","native")}else{t("weniger GPU-Last, weichere Kanten","lower GPU load, softer edges")}));
 let delay=if p.delay_ms==0{t("ohne Zusatzpause","no added delay").to_owned()}else{format!("{} ms {}",p.delay_ms,t("Pause zwischen Neuzeichnungen","redraw delay"))};
 ui.label(format!("{}: {delay}",t("Live-Vorschau","Live preview")));
 let (fixed,adaptive)=mesh_rate::rates(p.mesh_ms(120),p.mesh_ms(500),p.mesh_ms(1000),de);
 ui.label(format!("{}: {fixed} · {}: {adaptive}",t("Live-Mesh · Fix","Live mesh · Fixed"),t("Adaptiv / Manuell","Adaptive / Manual")));
 ui.small(t("FPS-Limits für die Mesh-Vorschau, nicht die Sensorrate. Weniger FPS entlasten die CPU.","Mesh preview FPS limits, not sensor rate. Lower FPS reduce CPU load."));
 ui.separator();ui.strong(t("Vom Vorschau-Regler unabhängig","Independent of the preview slider"));
 ui.label(t("Sensorrate, RAW-Aufzeichnung, Tracking, Voxelgröße, adaptive Fusion und finales Mesh.","Sensor rate, RAW recording, tracking, voxel size, adaptive fusion and final mesh."));
 });
        ui.small(t("Auto schätzt beim Start anhand der Hardware. Verschieben wählt manuell. Übernehmen wirkt ohne Neustart.","Auto estimates at startup from hardware. Drag to override. Apply without restarting."));
    }
}
