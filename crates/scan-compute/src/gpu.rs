//! Process-wide live compute selection, independent of the viewport and offline CLI.

use std::sync::{Arc, Mutex, OnceLock};
use std::task::{Context, Poll, Wake, Waker};

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum DeviceChoice {
    #[default]
    Auto,
    Cpu,
    Adapter {
        vendor: u32,
        device: u32,
    },
}

#[derive(Clone, Debug)]
pub struct DeviceInfo {
    pub choice: DeviceChoice,
    pub name: String,
    pub driver: String,
}

static CHOICE: OnceLock<DeviceChoice> = OnceLock::new();
static STATUS: Mutex<Option<String>> = Mutex::new(None);

/// Set once at startup, before the first live arm.
pub fn set_compute_choice(choice: DeviceChoice) {
    CHOICE.set(choice).expect("live compute choice already set");
}

/// Last live compute initialization, not the requested preference.
pub fn compute_status() -> Option<String> {
    STATUS.lock().unwrap().clone()
}

async fn hardware() -> Vec<(wgpu::Adapter, DeviceInfo)> {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
        backends: wgpu::Backends::VULKAN,
        ..wgpu::InstanceDescriptor::new_without_display_handle()
    });
    let mut devices = Vec::new();
    for adapter in instance.enumerate_adapters(wgpu::Backends::VULKAN).await {
        let info = adapter.get_info();
        use wgpu::DeviceType::{DiscreteGpu, IntegratedGpu};
        if !matches!(info.device_type, DiscreteGpu | IntegratedGpu) {
            continue;
        }
        let device = DeviceInfo {
            choice: DeviceChoice::Adapter {
                vendor: info.vendor,
                device: info.device,
            },
            name: info.name,
            driver: info.driver,
        };
        devices.push((adapter, device));
    }
    devices.sort_by_key(|(adapter, _)| {
        adapter.get_info().device_type != wgpu::DeviceType::DiscreteGpu
    });
    devices
}

fn device_profiles(devices: impl IntoIterator<Item = DeviceInfo>) -> Vec<DeviceInfo> {
    let mut groups: Vec<(DeviceInfo, usize)> = Vec::new();
    for info in devices {
        if let Some((_, count)) = groups.iter_mut().find(|(gpu, _)| gpu.choice == info.choice) {
            *count += 1;
        } else {
            groups.push((info, 1));
        }
    }
    groups
        .into_iter()
        .map(|(mut info, count)| {
            if count > 1 {
                info.name.push_str(&format!(" ({count}×)"));
            }
            info
        })
        .collect()
}

/// Vulkan hardware only, discrete GPUs first.
pub fn devices() -> Vec<DeviceInfo> {
    // wgpu 30 enumeration is async; the settings UI is synchronous.
    struct Caller(std::thread::Thread);
    impl Wake for Caller {
        fn wake(self: Arc<Self>) {
            self.0.unpark();
        }
    }
    let waker = Waker::from(Arc::new(Caller(std::thread::current())));
    let mut future = std::pin::pin!(hardware());
    loop {
        match future.as_mut().poll(&mut Context::from_waker(&waker)) {
            Poll::Ready(list) => return device_profiles(list.into_iter().map(|(_, info)| info)),
            Poll::Pending => std::thread::park(),
        }
    }
}

/// Synchronously open a Vulkan adapter (or `None` for CPU) together with its [`DeviceInfo`].
/// Intended for offline CLI benchmarks without touching the process-wide live compute choice.
pub fn open_device(choice: &DeviceChoice) -> Result<Option<(crate::ComputeContext, DeviceInfo)>, String> {
    if *choice == DeviceChoice::Cpu {
        return Ok(None);
    }
    struct Caller(std::thread::Thread);
    impl Wake for Caller {
        fn wake(self: Arc<Self>) {
            self.0.unpark();
        }
    }
    let waker = Waker::from(Arc::new(Caller(std::thread::current())));
    let mut future = std::pin::pin!(async {
        let (adapter, info) = hardware()
            .await
            .into_iter()
            .find(|(_, info)| *choice == DeviceChoice::Auto || info.choice == *choice)
            .ok_or_else(|| match choice {
                DeviceChoice::Adapter { vendor, device } => {
                    format!("Vulkan adapter {vendor:04x}:{device:04x} unavailable")
                }
                _ => "No Vulkan hardware adapter available".to_owned(),
            })?;
        let (device, queue) = adapter
            .request_device(&wgpu::DeviceDescriptor::default())
            .await
            .map_err(|e| format!("{}: {e}", info.name))?;
        Ok(Some((crate::ComputeContext::from_device(device, queue), info)))
    });
    loop {
        match future.as_mut().poll(&mut Context::from_waker(&waker)) {
            Poll::Ready(res) => return res,
            Poll::Pending => std::thread::park(),
        }
    }
}

async fn open(choice: &DeviceChoice) -> Result<Option<crate::ComputeContext>, String> {
    if *choice == DeviceChoice::Cpu {
        return Ok(None);
    }
    let (adapter, info) = hardware()
        .await
        .into_iter()
        .find(|(_, info)| *choice == DeviceChoice::Auto || info.choice == *choice)
        .ok_or_else(|| match choice {
            DeviceChoice::Adapter { vendor, device } => format!(
                "CPU Reference (Fallback: Vulkan adapter {vendor:04x}:{device:04x} unavailable)"
            ),
            _ => "CPU Reference (Fallback: no Vulkan hardware)".to_owned(),
        })?;
    let (device, queue) = adapter
        .request_device(&wgpu::DeviceDescriptor::default())
        .await
        .map_err(|e| format!("CPU Reference (Fallback: {}: {e})", info.name))?;
    Ok(Some(crate::ComputeContext::from_device(device, queue)))
}

pub(crate) async fn live() -> Result<Option<crate::ComputeContext>, String> {
    let result = open(CHOICE.get_or_init(DeviceChoice::default)).await;
    let status = match &result {
        Ok(Some(ctx)) => {
            let info = ctx.adapter_info();
            format!("Vulkan: {} ({})", info.name, info.driver)
        }
        Ok(None) => "CPU Reference".to_owned(),
        Err(reason) => reason.clone(),
    };
    *STATUS.lock().unwrap() = Some(status);
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ComputeContext;

    #[test]
    fn one_profile_per_pci_id_in_first_seen_order() {
        let gpu = |vendor, device| DeviceInfo {
            choice: DeviceChoice::Adapter { vendor, device },
            name: "GPU".into(),
            driver: "driver".into(),
        };
        let profiles = device_profiles([gpu(2, 1), gpu(1, 1), gpu(2, 2), gpu(2, 1)]);
        assert_eq!(profiles.len(), 3);
        assert_eq!(profiles[0].choice, gpu(2, 1).choice);
        assert_eq!(profiles[0].name, "GPU (2×)");
        assert_eq!(profiles[1].choice, gpu(1, 1).choice);
        assert_eq!(profiles[1].name, "GPU");
        assert_eq!(profiles[2].choice, gpu(2, 2).choice);
    }

    #[test]
    fn cpu_is_explicit_and_missing_adapter_reports_fallback() {
        assert!(
            pollster::block_on(open(&DeviceChoice::Cpu))
                .unwrap()
                .is_none()
        );
        let missing = DeviceChoice::Adapter {
            vendor: 0xffff,
            device: 0xffff,
        };
        let Err(reason) = pollster::block_on(open(&missing)) else {
            panic!("missing adapter must not silently select a different GPU");
        };
        assert!(
            reason.contains("CPU Reference") && reason.contains("Fallback"),
            "{reason}"
        );
        assert!(reason.contains("ffff:ffff"), "{reason}");
    }

    #[test]
    #[ignore = "requires Vulkan hardware; optionally set SCAN_TEST_VENDOR to a hex vendor ID"]
    fn live_adapter_dispatch() {
        let devices = devices();
        let expected = match std::env::var("SCAN_TEST_VENDOR") {
            Ok(hex) => {
                let id = u32::from_str_radix(&hex, 16).unwrap();
                let gpu = devices
                    .iter()
                    .find(|gpu| {
                        matches!(gpu.choice,
                    DeviceChoice::Adapter { vendor, .. } if vendor == id)
                    })
                    .expect("GPU not found");
                set_compute_choice(gpu.choice.clone());
                gpu
            }
            Err(_) => devices.first().expect("no hardware adapter"),
        };
        assert_eq!(compute_status(), None);
        let ctx = pollster::block_on(ComputeContext::new_live())
            .unwrap()
            .unwrap();
        let actual = ctx.adapter_info();
        assert_eq!(actual.backend, wgpu::Backend::Vulkan);
        assert_eq!(
            expected.choice,
            DeviceChoice::Adapter {
                vendor: actual.vendor,
                device: actual.device,
            }
        );
        assert!(compute_status().unwrap().contains(&actual.name));
        let pipeline = ctx.create_pipeline(
            "test",
            "
            @group(0) @binding(0) var<uniform> factor: vec4f;
            @group(0) @binding(1) var<storage, read> input_data: vec4f;
            @group(0) @binding(2) var<storage, read_write> result: vec4f;
            @compute @workgroup_size(1) fn main() { result = input_data * factor; }
        ",
            "main",
        );
        let result = ctx
            .dispatch_1d(
                &pipeline,
                bytemuck::bytes_of(&[2f32; 4]),
                bytemuck::bytes_of(&[1f32, 2., 3., 4.]),
                1,
                1,
            )
            .unwrap();
        assert_eq!(result, [[2., 4., 6., 8.]]);
        eprintln!("{}: {result:?}", actual.name);
    }
}
