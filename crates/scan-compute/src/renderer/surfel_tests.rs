use super::*;

#[test]
fn missing_normals_are_not_encoded_as_valid_surface_directions() {
    let cloud = PointCloudBuffer {
        positions: vec![[0.; 3]; 5],
        normals: vec![[0., 1., 0.], [0.; 3], [f32::NAN; 3], [f32::INFINITY; 3]],
        ..Default::default()
    };
    let mut points = Vec::new();
    ViewportRenderer::pack_points(&mut points, &cloud, 0..5);
    // Neither signed coordinate of an ordinary oct encoding can be -32768.
    assert_ne!(points[0].normal_oct, 0x8000_8000);
    assert!(points[1..].iter().all(|p| p.normal_oct == 0x8000_8000));
}

#[test]
#[ignore = "requires Vulkan (including software Vulkan)"]
fn surfel_projection_follows_the_surface_even_at_grazing_angles() {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
        backends: wgpu::Backends::VULKAN,
        ..wgpu::InstanceDescriptor::new_without_display_handle()
    });
    let adapter = pollster::block_on(instance.request_adapter(&Default::default())).unwrap();
    let (device, queue) = pollster::block_on(adapter.request_device(&Default::default())).unwrap();
    eprintln!("Adapter: {}", device.adapter_info().name);
    let mut renderer = ViewportRenderer::new(&device, 256, 256);
    // Substitute a readable target only in this test, leaving the production usage unchanged.
    let target = device.create_texture(&wgpu::TextureDescriptor {
        label: None,
        size: renderer.color_texture.size(),
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: COLOR_FORMAT,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    renderer.color_view = target.create_view(&Default::default());
    let camera = OrbitCamera {
        orientation: [1., 0., 0., 0.],
        target: [0.; 3],
        distance: 25.,
        ..Default::default()
    };
    let mut cloud = PointCloudBuffer {
        positions: vec![camera.target],
        point_spacing_mm: 2.,
        ..Default::default()
    };
    let id = SceneNodeId(1);
    let mut footprint = |normals, transform| {
        cloud.revision += 1;
        cloud.normals = normals;
        renderer.sync_point_cloud(&device, &queue, id, &cloud);
        let item = RenderItem {
            id,
            transform,
            is_mesh: false,
        };
        renderer.render(&device, &queue, &camera, &[item], ShadingMode::Solid, false);
        let data = pixels(&device, &queue, &target);
        let mut cols = [false; 256];
        let mut rows = [false; 256];
        let (pixels, _) = data.as_chunks::<4>();
        for (i, rgba) in pixels.iter().enumerate() {
            if rgba != &pixels[0] {
                cols[i % 256] = true;
                rows[i / 256] = true;
            }
        }
        let size = (
            cols.iter().filter(|&&b| b).count(),
            rows.iter().filter(|&&b| b).count(),
        );
        eprintln!("{:?}: {size:?}", cloud.normals);
        size
    };
    let identity = identity_mat4();
    let front = footprint(vec![[0., 0., 1.]], identity);
    assert!(front.0 >= 40 && front.0 == front.1);
    let tilted = [0.96_f32.sqrt(), 0., 0.2];
    let side = footprint(vec![tilted], identity);
    assert!((7..=10).contains(&side.0) && side.1.abs_diff(front.1) <= 2);
    assert_eq!(footprint(vec![tilted.map(|v| -v)], identity), side);
    let mut rotated = identity;
    rotated[0] = [0., 0., -1., 0.];
    rotated[2] = [1., 0., 0., 0.];
    assert_eq!(footprint(vec![[0., 0., 1.]], rotated), (0, 0));
    assert_eq!(footprint(vec![], identity), front);
    assert_eq!(footprint(vec![[0.; 3]], identity), front);
}

fn pixels(device: &wgpu::Device, queue: &wgpu::Queue, target: &wgpu::Texture) -> Vec<u8> {
    let stride = target.width() * 4;
    let readback = device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: u64::from(stride * target.height()),
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let mut encoder = device.create_command_encoder(&Default::default());
    encoder.copy_texture_to_buffer(
        target.as_image_copy(),
        wgpu::TexelCopyBufferInfo {
            buffer: &readback,
            layout: wgpu::TexelCopyBufferLayout {
                bytes_per_row: Some(stride),
                ..Default::default()
            },
        },
        target.size(),
    );
    let submission = queue.submit([encoder.finish()]);
    let (tx, rx) = std::sync::mpsc::channel();
    readback.map_async(wgpu::MapMode::Read, .., move |r| tx.send(r).unwrap());
    device
        .poll(wgpu::PollType::Wait {
            submission_index: Some(submission),
            timeout: Some(std::time::Duration::from_secs(10)),
        })
        .unwrap();
    rx.recv().unwrap().unwrap();
    readback.get_mapped_range(..).unwrap().to_vec()
}
