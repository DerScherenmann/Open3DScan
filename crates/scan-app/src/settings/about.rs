use egui::{RichText, Ui};

// Keep credits explicit: Git aliases, emails and local paths do not belong in the UI.
const CREDITS: &[(&str, &str, &str)] = &[
    (
        "Robert Nickel",
        "Originalprojekt Open3DScan",
        "Original Open3DScan project",
    ),
    (
        "Jens Haertel",
        "Weiterentwicklung und Scannertests",
        "Development and scanner testing",
    ),
    (
        "Hermes Agent",
        "KI-gestützte Entwicklungsarbeit",
        "AI-assisted development",
    ),
];

pub(super) fn show(ui: &mut Ui, de: bool) {
    let t = |a: &'static str, b: &'static str| if de { a } else { b };
    ui.group(|ui| {
        ui.set_width(ui.available_width());
        ui.label(RichText::new("Open3DScan").size(23.).strong());
        ui.label(t(
            "3D-Scanning und Rekonstruktion",
            "3D scanning and reconstruction",
        ));
        ui.add_space(6.);
        ui.horizontal_wrapped(|ui| {
            ui.monospace(crate::launch::APP_VERSION);
            if ui.button(t("Version kopieren", "Copy version")).clicked() {
                ui.ctx().copy_text(crate::launch::version());
            }
        });
        ui.small(format!(
            "Capture RC1 · Git {} · {} / {}",
            crate::launch::REVISION,
            std::env::consts::OS,
            std::env::consts::ARCH
        ));
    });
    ui.add_space(10.);
    ui.strong(t("Mitwirkende & Credits", "Contributors & credits"));
    for &(name, german, english) in CREDITS {
        ui.horizontal_wrapped(|ui| {
            ui.strong(name);
            ui.label(t(german, english));
        });
    }
    ui.add_space(6.);
    ui.separator();
    ui.label(t(
        "Technik: Rust, egui, wgpu und Vulkan",
        "Built with Rust, egui, wgpu and Vulkan",
    ));
    ui.label(format!(
        "{}: {}",
        t("Lizenz", "License"),
        env!("CARGO_PKG_LICENSE")
    ));
    ui.horizontal_wrapped(|ui| {
        ui.hyperlink_to(
            t("Originalprojekt", "Upstream"),
            "https://github.com/DerScherenmann/Open3DScan",
        );
        ui.hyperlink_to(
            t("Entwicklungszweig", "Development fork"),
            "https://github.com/jenhaert/Open3DScan",
        );
    });
}
