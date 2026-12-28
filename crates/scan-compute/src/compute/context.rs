//! Shared Vulkan/wgpu execution context and reusable scratch buffers for modular compute stages.

use std::sync::Mutex;

#[derive(Default)]
struct ScratchBuffers {
    uniform: Option<wgpu::Buffer>,
    source: Option<wgpu::Buffer>,
    output: Option<wgpu::Buffer>,
    readback: Option<wgpu::Buffer>,
    cached_bind: Option<(usize, wgpu::BindGroup)>,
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
) -> bool {
    let size = size.max(16);
    if slot.as_ref().is_none_or(|b| b.size() < size) {
        *slot = Some(device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("scan-compute scratch"),
            size,
            usage,
            mapped_at_creation: false,
        }));
        true
    } else {
        false
    }
}

pub struct ComputeContext {
    device: wgpu::Device,
    queue: wgpu::Queue,
    scratch: ComputeScratch,
}

impl ComputeContext {
    /// Live only: `None` requests CPU; errors require a visible CPU fallback.
    pub async fn new_live() -> Result<Option<Self>, String> {
        crate::gpu::live().await
    }

    pub(crate) fn adapter_info(&self) -> wgpu::AdapterInfo {
        self.device.adapter_info()
    }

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

    pub fn create_pipeline(
        &self,
        label: &str,
        wgsl: &str,
        entry_point: &str,
    ) -> wgpu::ComputePipeline {
        let shader = self
            .device
            .create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some(label),
                source: wgpu::ShaderSource::Wgsl(wgsl.into()),
            });
        self.device
            .create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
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
        self.dispatch_1d_slices_with_scratch(
            &self.scratch,
            pipeline,
            uniform_bytes,
            &[input_bytes],
            outputs,
            threads,
            true,
        )
    }

    /// Run a 1D compute pass with multiple contiguous input slices (e.g. `&[left, right]`),
    /// uploading each slice directly to GPU memory without concatenating on CPU.
    pub fn dispatch_1d_slices(
        &self,
        pipeline: &wgpu::ComputePipeline,
        uniform_bytes: &[u8],
        input_slices: &[&[u8]],
        outputs: usize,
        threads: u32,
    ) -> Result<Vec<[f32; 4]>, String> {
        self.dispatch_1d_slices_with_scratch(
            &self.scratch,
            pipeline,
            uniform_bytes,
            input_slices,
            outputs,
            threads,
            true,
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
        self.dispatch_1d_slices_with_scratch(
            scratch_slot,
            pipeline,
            uniform_bytes,
            &[input_bytes],
            outputs,
            threads,
            true,
        )
    }

    /// Core 1D compute dispatch with direct multi-slice upload, cached `BindGroup`, and optional
    /// output clear (skip when the shader writes every output index unconditionally).
    #[allow(clippy::too_many_arguments)]
    pub fn dispatch_1d_slices_with_scratch(
        &self,
        scratch_slot: &ComputeScratch,
        pipeline: &wgpu::ComputePipeline,
        uniform_bytes: &[u8],
        input_slices: &[&[u8]],
        outputs: usize,
        threads: u32,
        clear_output: bool,
    ) -> Result<Vec<[f32; 4]>, String> {
        if outputs == 0 {
            return Ok(Vec::new());
        }
        let raw_in_len: usize = input_slices.iter().map(|s| s.len()).sum();
        let padded_in_len = raw_in_len.next_multiple_of(4);
        let bytes = (outputs * 16) as u64;
        let max_storage = self.device.limits().max_storage_buffer_binding_size;
        if bytes > max_storage
            || padded_in_len as u64 > max_storage
            || threads.div_ceil(64) > self.device.limits().max_compute_workgroups_per_dimension
        {
            return Err("compute frame exceeds Vulkan buffer limit".into());
        }
        let mut scratch = scratch_slot
            .0
            .lock()
            .map_err(|_| "Compute scratch lock poisoned")?;
        let mut reallocated = false;
        reallocated |= reserve(
            &self.device,
            &mut scratch.uniform,
            uniform_bytes.len() as u64,
            wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        );
        reallocated |= reserve(
            &self.device,
            &mut scratch.source,
            padded_in_len as u64,
            wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        );
        reallocated |= reserve(
            &self.device,
            &mut scratch.output,
            bytes,
            wgpu::BufferUsages::STORAGE
                | wgpu::BufferUsages::COPY_SRC
                | wgpu::BufferUsages::COPY_DST,
        );
        reallocated |= reserve(
            &self.device,
            &mut scratch.readback,
            bytes,
            wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        );
        if reallocated {
            scratch.cached_bind = None;
        }
        let ScratchBuffers {
            uniform,
            source,
            output,
            readback,
            cached_bind,
        } = &mut *scratch;
        let uniform = uniform.as_ref().unwrap();
        let source = source.as_ref().unwrap();
        let output = output.as_ref().unwrap();
        let readback = readback.as_ref().unwrap();
        self.queue.write_buffer(uniform, 0, uniform_bytes);
        if input_slices.iter().all(|s| s.len().is_multiple_of(4)) {
            let mut offset = 0u64;
            for slice in input_slices {
                if !slice.is_empty() {
                    self.queue.write_buffer(source, offset, slice);
                    offset += slice.len() as u64;
                }
            }
        } else {
            let mut merged = Vec::with_capacity(padded_in_len);
            for slice in input_slices {
                merged.extend_from_slice(slice);
            }
            merged.resize(padded_in_len, 0);
            self.queue.write_buffer(source, 0, &merged);
        }

        let pipeline_key = pipeline as *const wgpu::ComputePipeline as usize;
        if cached_bind
            .as_ref()
            .is_none_or(|(k, _)| *k != pipeline_key)
        {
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
            *cached_bind = Some((pipeline_key, bind));
        }
        let bind = &cached_bind.as_ref().unwrap().1;
        let mut encoder = self.device.create_command_encoder(&Default::default());
        if clear_output {
            // Kernels may leave invalid entries unwritten; reused output must start empty.
            encoder.clear_buffer(output, 0, Some(bytes));
        }
        {
            let mut pass = encoder.begin_compute_pass(&Default::default());
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, bind, &[]);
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

    /// Run a 2D compute pass with a custom workgroup grid, returning the raw readback bytes.
    ///
    /// Unlike [`Self::dispatch_1d`], the output is not interpreted as `vec4<f32>`; stages that
    /// emit compact records (e.g. marker coarse segmentation) decode the bytes themselves.
    /// The output buffer is shared scratch and may contain stale bytes beyond what the kernel
    /// writes this frame — callers must bound their decode with an explicit count.
    pub fn dispatch_2d(
        &self,
        pipeline: &wgpu::ComputePipeline,
        uniform_bytes: &[u8],
        input_bytes: &[u8],
        output_bytes: usize,
        workgroups: [u32; 2],
    ) -> Result<Vec<u8>, String> {
        if output_bytes == 0 || workgroups[0] == 0 || workgroups[1] == 0 {
            return Ok(Vec::new());
        }
        let max_storage = self.device.limits().max_storage_buffer_binding_size;
        let max_workgroups = self.device.limits().max_compute_workgroups_per_dimension;
        if output_bytes as u64 > max_storage
            || input_bytes.len() as u64 > max_storage
            || workgroups[0] > max_workgroups
            || workgroups[1] > max_workgroups
        {
            return Err("compute frame exceeds Vulkan buffer limit".into());
        }
        let mut scratch = self
            .scratch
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
            output_bytes as u64,
            wgpu::BufferUsages::STORAGE
                | wgpu::BufferUsages::COPY_SRC
                | wgpu::BufferUsages::COPY_DST,
        );
        reserve(
            &self.device,
            &mut scratch.readback,
            output_bytes as u64,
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
        {
            let mut pass = encoder.begin_compute_pass(&Default::default());
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, &bind, &[]);
            pass.dispatch_workgroups(workgroups[0], workgroups[1], 1);
        }
        encoder.copy_buffer_to_buffer(output, 0, readback, 0, output_bytes as u64);
        let submission = self.queue.submit([encoder.finish()]);

        let (tx, rx) = std::sync::mpsc::channel();
        readback.map_async(wgpu::MapMode::Read, 0..output_bytes as u64, move |r| {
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
            Ok(readback
                .get_mapped_range(0..output_bytes as u64)
                .map_err(|e| e.to_string())?
                .to_vec())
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
