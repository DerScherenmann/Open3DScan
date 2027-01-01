pub mod app;
pub mod icons;
pub mod interaction;
mod launch;
mod single_instance;
mod hole_tool;
mod paint;
pub mod panels;
mod preferences;
mod controls;
mod calibration_library;
mod scanner_settings;
mod hardware;
mod quick_test;
mod performance_profile;
mod settings;
mod settings_nav;
pub mod theme;
pub mod ui_kit;
pub mod viewport;
pub mod window_state;

use app::RaptorStudioApp;
use scan_api::ScannerBackend;
use scan_backend::{MockScannerBackend, WorkerBackend};
use window_state::WindowState;

fn main() -> eframe::Result {
    // Refuse even a setuid launch before reading preferences, USB discovery or eframe.
    if !hardware::normal_user(unsafe { libc::getuid() }, unsafe { libc::geteuid() }) {
        eprintln!("Open3DScan darf nicht als root laufen. / Never run Open3DScan as root.");
        std::process::exit(1);
    }
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--hardware-check") {
        std::process::exit(hardware::diagnose());
    }
    if args.iter().any(|a| a == "--version" || a == "-V") {
        println!("{}", launch::version());
        return Ok(());
    }
    let use_mock = args.iter().any(|a| a == "--mock");
    let use_live = args.iter().any(|a| a == "--live");
    let smoke_frames = args
        .windows(2)
        .find(|w| w[0] == "--smoke-frames")
        .and_then(|w| w[1].parse::<u32>().ok());

    let mode = match launch::select_backend(use_mock, use_live, smoke_frames.is_some()) {
        Ok(mode) => mode,
        Err(message) => {
            eprintln!("{message}");
            std::process::exit(2);
        }
    };
    // Keep the OS lock alive through run_native, before preferences or USB access.
    let _instance_guard = match single_instance::InstanceGuard::acquire() {
        Ok(Some(guard)) => guard,
        Ok(None) => {
            return startup_notice(
                "Open3DScan läuft bereits",
                "Es läuft bereits eine andere Instanz von Open3DScan.\n\nBitte verwende das bereits geöffnete Fenster. Diese zusätzliche Instanz wird beendet.".into(),
            );
        }
        Err(error) => {
            return startup_notice(
                "Open3DScan konnte nicht gestartet werden",
                format!("Die Instanzprüfung ist fehlgeschlagen:\n{error}\n\nZum Schutz vor gleichzeitigem Scannerzugriff wird der Start abgebrochen."),
            );
        }
    };
    eprintln!("{}", launch::version());
    let prefs = preferences::Preferences::load();
    scan_compute::gpu::set_compute_choice(prefs.compute.clone());
    let target = match prefs.render {
        scan_compute::gpu::DeviceChoice::Adapter { vendor, device } => Some((vendor, device)),
        _ => None,
    };
    let backend: Box<dyn ScannerBackend> = match mode {
        launch::BackendMode::Mock => {
            eprintln!("Explicit MOCK/SMOKE mode: synthetic data, not a hardware recording");
            Box::new(MockScannerBackend::new())
        }
        launch::BackendMode::Live => Box::new(WorkerBackend::for_dashboard_with_storage(
            prefs.ssd_limit_mib(),
        )),
    };

    let wgpu_options = egui_wgpu::WgpuConfiguration {
        wgpu_setup: egui_wgpu::WgpuSetup::CreateNew(egui_wgpu::WgpuSetupCreateNew {
            instance_descriptor: wgpu::InstanceDescriptor {
                backends: wgpu::Backends::VULKAN,
                ..wgpu::InstanceDescriptor::new_without_display_handle()
            },
            power_preference: wgpu::PowerPreference::HighPerformance,
            native_adapter_selector: Some(std::sync::Arc::new(move |adapters, surface| {
                let cards: Vec<_> = adapters
                    .iter()
                    .map(|adapter| {
                        let info = adapter.get_info();
                        let rank = match info.device_type {
                            wgpu::DeviceType::DiscreteGpu => 3,
                            wgpu::DeviceType::IntegratedGpu => 2,
                            wgpu::DeviceType::Cpu => 0,
                            _ => 1,
                        };
                        (
                            info.vendor,
                            info.device,
                            surface.is_none_or(|s| adapter.is_surface_supported(s)),
                            rank,
                        )
                    })
                    .collect();
                let index = settings_nav::select(&cards, target)
                    .ok_or_else(|| "No compatible Vulkan presentation adapter".to_owned())?;
                let chosen = &adapters[index];
                eprintln!(
                    "Viewport Vulkan: {} ({:04x}:{:04x})",
                    chosen.get_info().name,
                    cards[index].0,
                    cards[index].1
                );
                if target.is_some_and(|id| id != (cards[index].0, cards[index].1)) {
                    eprintln!("Requested viewport GPU unavailable; automatic fallback");
                }
                Ok(chosen.clone())
            })),
            ..egui_wgpu::WgpuSetupCreateNew::without_display_handle()
        }),
        ..Default::default()
    };

    ensure_wayland_branding();
    let saved_window = WindowState::load();
    let viewport = saved_window.apply_to_viewport(
        egui::ViewportBuilder::default()
            .with_title(format!("Open3DScan {} — Capture RC1", launch::APP_VERSION))
            .with_app_id("Open3DScan")
            .with_icon(icons::app_icon())
            .with_min_inner_size([960.0, 620.0]),
    );

    let options = eframe::NativeOptions {
        viewport,
        multisampling: 0,
        depth_buffer: 0,
        renderer: eframe::Renderer::Wgpu,
        wgpu_options,
        ..Default::default()
    };

    eframe::run_native(
        "Open3DScan",
        options,
        Box::new(move |cc| {
            Ok(Box::new(RaptorStudioApp::new(
                cc,
                backend,
                saved_window,
                smoke_frames,
            ).with_dashboard()))
        }),
    )
}

/// Wayland compositors resolve window/taskbar icons via `<app_id>.desktop` + hicolor icon theme.
/// Seed user-local icon and desktop metadata on first Wayland launch if not already installed,
/// without overwriting an existing launcher entry.
fn ensure_wayland_branding() {
    if std::env::var_os("WAYLAND_DISPLAY").is_none() {
        return;
    }
    let data_root = std::env::var_os("XDG_DATA_HOME")
        .map(std::path::PathBuf::from)
        .filter(|p| p.is_absolute())
        .or_else(|| std::env::var_os("HOME").map(|h| std::path::PathBuf::from(h).join(".local/share")));
    let Some(root) = data_root else { return };

    let icon_path = root.join("icons/hicolor/256x256/apps/Open3DScan.png");
    if !icon_path.exists() {
        if let Some(parent) = icon_path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let _ = std::fs::write(&icon_path, include_bytes!("../../../assets/branding/app-icon-256.png"));
    }

    let desktop_path = root.join("applications/Open3DScan.desktop");
    if !desktop_path.exists() {
        if let Some(parent) = desktop_path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let exe = std::env::current_exe()
            .ok()
            .and_then(|p| p.into_os_string().into_string().ok())
            .unwrap_or_else(|| "scan-app".into());
        let entry = format!(
            "[Desktop Entry]\n\
             Type=Application\n\
             Name=Open3DScan\n\
             Exec=\"{exe}\"\n\
             Icon=Open3DScan\n\
             StartupWMClass=Open3DScan\n\
             NoDisplay=true\n\
             Terminal=false\n\
             Categories=Graphics;3DGraphics;\n"
        );
        let _ = std::fs::write(&desktop_path, entry);
    }
}

fn startup_notice(title: &str, message: String) -> eframe::Result {
    eprintln!("{title}: {message}");
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(title)
            .with_app_id("Open3DScan")
            .with_icon(icons::app_icon())
            .with_inner_size([500.0, 200.0])
            .with_resizable(false),
        ..Default::default()
    };
    eframe::run_native(
        title,
        options,
        Box::new(move |_| Ok(Box::new(StartupNotice(message)))),
    )
}

struct StartupNotice(String);

impl eframe::App for StartupNotice {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        ui.add_space(12.0);
        ui.label(&self.0);
        ui.add_space(16.0);
        if ui.button("OK – Schließen").clicked()
            || ui.input(|input| input.key_pressed(egui::Key::Enter) || input.key_pressed(egui::Key::Escape))
        {
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }
}
