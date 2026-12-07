pub mod app;
pub mod icons;
pub mod interaction;
pub mod panels;
pub mod theme;
pub mod ui_kit;
pub mod viewport;
pub mod window_state;

use app::RaptorStudioApp;
use scan_api::ScannerBackend;
use scan_backend::{MockScannerBackend, WorkerBackend};
use window_state::WindowState;

fn main() -> eframe::Result {
    let args: Vec<String> = std::env::args().collect();
    let use_mock = args.iter().any(|a| a == "--mock");
    let use_live = args.iter().any(|a| a == "--live");
    let smoke_frames = args
        .windows(2)
        .find(|w| w[0] == "--smoke-frames")
        .and_then(|w| w[1].parse::<u32>().ok());

    let backend: Box<dyn ScannerBackend> = if use_mock || !use_live {
        if !use_mock {
            eprintln!("Starting Open3DScan Studio in --mock mode (pass --live for hardware)");
        }
        Box::new(MockScannerBackend::new())
    } else {
        Box::new(WorkerBackend::new())
    };

    let wgpu_options = egui_wgpu::WgpuConfiguration {
        wgpu_setup: egui_wgpu::WgpuSetup::CreateNew(egui_wgpu::WgpuSetupCreateNew {
            instance_descriptor: wgpu::InstanceDescriptor {
                backends: wgpu::Backends::VULKAN,
                ..wgpu::InstanceDescriptor::new_without_display_handle()
            },
            power_preference: wgpu::PowerPreference::HighPerformance,
            ..egui_wgpu::WgpuSetupCreateNew::without_display_handle()
        }),
        ..Default::default()
    };

    let saved_window = WindowState::load();
    let viewport = saved_window.apply_to_viewport(
        egui::ViewportBuilder::default()
            .with_title("CrealityRaptorReverse — Vulkan 3D Scanning Studio")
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
        "CrealityRaptorReverse",
        options,
        Box::new(move |cc| {
            Ok(Box::new(RaptorStudioApp::new(
                cc,
                backend,
                saved_window,
                smoke_frames,
            )))
        }),
    )
}
