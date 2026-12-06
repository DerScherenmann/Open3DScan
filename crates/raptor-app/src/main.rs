pub mod bindings;

use bindings::{MockRaptorBackend, RaptorBackend};

fn main() {
    let backend: Box<dyn RaptorBackend> = Box::new(MockRaptorBackend::new());
    let snap = backend.snapshot();
    println!(
        "raptor-app ready: {} (FW {}, {} scene nodes, {} points)",
        snap.device.product_name,
        snap.device.firmware_version,
        snap.scene.len(),
        snap.device.total_points
    );
}
