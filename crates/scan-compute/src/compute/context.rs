//! Shared Vulkan/wgpu execution context and reusable scratch buffers for modular compute stages.

use std::sync::Mutex;

#[derive(Default)]
struct ScratchBuffers {
    uniform: Option<wgpu::Buffer>,
    source: Option<wgpu::Buffer>,
    output: Option<wgpu::Buffer>,
    readback: Option<wgpu::Buffer>,
}

/// Reusable per-stage GPU scratch buffers so concurrent threads (e.g. stripe extraction
/// and background TSDF sampling) do not serialize on a single shared buffer lock.
#[derive(Default)]
pub struct ComputeScratch(Mutex<ScratchBuffers>);

impl ComputeScratch {
    pub fn new() -> Self {
        Self::default()
    }
}

fn reserve(
    device: &wgpu::Device,
    slot: &mut Option<wgpu::Buffer>,
    size: u64,
    usage: wgpu::BufferUsages,
) {
    let size = size.max(16);
    if slot.as_ref().is_none_or(|b| b.size() < size) {
        *slot = Some(device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("scan-compute scratch"),
            size,
            usage,
            mapped_at_creation: false,
        }));
    }
}

pub struct ComputeContext {
    device: wgpu::Device,
    queue: wgpu::Queue,
    scratch: ComputeScratch,
}

impl ComputeContext {
    pub async fn new_vulkan() -> Result<Self, String> {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::VULKAN,
            ..wgpu::InstanceDescriptor::new_without_display_handle()
        });
        let adapter = instance
            .request_adapter(&wgpu::RequestAdapterOptions::default())
            .await
            .map_err(|e| e.to_string())?;
        let (device, queue) = adapter
            .request_device(&wgpu::DeviceDescriptor::default())
            .await
            .map_err(|e| e.to_string())?;
        Ok(Self::from_device(device, queue))
    }

    pub fn from_device(device: wgpu::Device, queue: wgpu::Queue) -> Self {
        Self {
            device,
            queue,
            scratch: ComputeScratch::new(),
        }
    }

    pub fn create_pipeline(&self, label: &str, wgsl: &str, entry_point: &str) -> wgpu::ComputePipeline {
        let shader = self.device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some(label),
            source: wgpu::ShaderSource::Wgsl(wgsl.into()),
        });
        self.device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some(label),
            layout: None,
            module: &shader,
            entry_point: Some(entry_point),
            compilation_options: Default::default(),
            cache: None,
        })
    }

    /// Run a 1D compute pass using shared scratch buffers and return `outputs` `vec4<f32>` elements.
    pub fn dispatch_1d(
        &self,
        pipeline: &wgpu::ComputePipeline,
        uniform_bytes: &[u8],
        input_bytes: &[u8],
        outputs: usize,
        threads: u32,
    ) -> Result<Vec<[f32; 4]>, String> {
        self.dispatch_1d_with_scratch(
            &self.scratch,
            pipeline,
            uniform_bytes,
            input_bytes,
            outputs,
            threads,
        )
    }

    /// Run a 1D compute pass using a caller-owned [`ComputeScratch`] slot so independent stages
    /// can submit and read back concurrently on separate threads.
    pub fn dispatch_1d_with_scratch(
        &self,
        scratch_slot: &ComputeScratch,
        pipeline: &wgpu::ComputePipeline,
        uniform_bytes: &[u8],
        input_bytes: &[u8],
        outputs: usize,
        threads: u32,
    ) -> Result<Vec<[f32; 4]>, String> {
        if outputs == 0 {
            return Ok(Vec::new());
        }
        let bytes = (outputs * 16) as u64;
        let max_storage = self.device.limits().max_storage_buffer_binding_size;
        if bytes > max_storage
            || input_bytes.len() as u64 > max_storage
            || threads.div_ceil(64) > self.device.limits().max_compute_workgroups_per_dimension
        {
            return Err("compute frame exceeds Vulkan buffer limit".into());
        }
        let mut scratch = scratch_slot
            .0
            .lock()
            .map_err(|_| "Compute scratch lock poisoned")?;
        reserve(
            &self.device,
            &mut scratch.uniform,
            uniform_bytes.len() as u64,
            wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        );
        reserve(
            &self.device,
            &mut scratch.source,
            input_bytes.len() as u64,
            wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        );
        reserve(
            &self.device,
            &mut scratch.output,
            bytes,
            wgpu::BufferUsages::STORAGE
                | wgpu::BufferUsages::COPY_SRC
                | wgpu::BufferUsages::COPY_DST,
        );
        reserve(
            &self.device,
            &mut scratch.readback,
            bytes,
            wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        );
        let uniform = scratch.uniform.as_ref().unwrap();
        let source = scratch.source.as_ref().unwrap();
        let output = scratch.output.as_ref().unwrap();
        let readback = scratch.readback.as_ref().unwrap();
        self.queue.write_buffer(uniform, 0, uniform_bytes);
        self.queue.write_buffer(source, 0, input_bytes);

        let bind = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: None,
            layout: &pipeline.get_bind_group_layout(0),
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: uniform.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: source.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: output.as_entire_binding(),
                },
            ],
        });
        let mut encoder = self.device.create_command_encoder(&Default::default());
        // Kernels may leave invalid entries unwritten; reused output must start empty.
        encoder.clear_buffer(output, 0, Some(bytes));
        {
            let mut pass = encoder.begin_compute_pass(&Default::default());
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, &bind, &[]);
            pass.dispatch_workgroups(threads.div_ceil(64), 1, 1);
        }
        encoder.copy_buffer_to_buffer(output, 0, readback, 0, bytes);
        let submission = self.queue.submit([encoder.finish()]);

        let (tx, rx) = std::sync::mpsc::channel();
        readback.map_async(wgpu::MapMode::Read, 0..bytes, move |r| {
            let _ = tx.send(r);
        });
        let result = (|| {
            self.device
                .poll(wgpu::PollType::Wait {
                    submission_index: Some(submission),
                    timeout: Some(std::time::Duration::from_secs(10)),
                })
                .map_err(|e| e.to_string())?;
            rx.recv()
                .map_err(|e| e.to_string())?
                .map_err(|e| e.to_string())?;
            let mapped = readback
                .get_mapped_range(0..bytes)
                .map_err(|e| e.to_string())?;
            Ok(bytemuck::cast_slice::<u8, [f32; 4]>(&mapped).to_vec())
        })();
        readback.unmap();
        result
    }

    #[cfg(test)]
    pub(crate) fn output_buffer_capacity(&self) -> Option<u64> {
        self.scratch
            .0
            .lock()
            .ok()
            .and_then(|s| s.output.as_ref().map(|b| b.size()))
    }
}
