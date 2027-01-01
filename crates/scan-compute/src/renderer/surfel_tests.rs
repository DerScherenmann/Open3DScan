use super::*;

#[test]
fn live_upload_samples_only_supported_triangles_and_keeps_source_indices() {
    use crate::live_preview::{PreviewChunk, PreviewFrame, PreviewPublisher};
    use std::sync::Arc;
    let mut cloud = PointCloudBuffer {
        positions: vec![
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [1., 1., 1.],
            [3., 3., 3.],
        ],
        colors_rgba: (0..5).map(|i| [i, 0, 0, 255]).collect(),
        ..Default::default()
    };
    let mut publisher = PreviewPublisher::default();
    let chunk = PreviewChunk::new(
        [2, -1, 0],
        cloud.positions.clone(),
        vec![0, 1, 8, 9 | (1 << 11), 18],
    );
    publisher.publish(&cloud, vec![(0, Arc::new(chunk))]);
    let preview = PreviewFrame::lookup(&cloud).unwrap();
    let mut points = Vec::new();
    ViewportRenderer::pack_display_points(&mut points, &cloud, 1..5, Some(&preview));
    for (i, p) in points.iter().enumerate() {
        assert_eq!(p.color_rgba8.to_le_bytes(), cloud.colors_rgba[i + 1]);
        if i == 3 {
            assert_eq!(p.position, cloud.positions[4]);
            continue;
        }
        assert_ne!(p.position, cloud.positions[i + 1]);
        let [x, y, z] = p.position;
        assert!((z - x.min(y)).abs() < 1e-6, "wrong diagonal or off surface");
    }
    cloud.selected = vec![true; 5];
    assert!(PreviewFrame::lookup(&cloud).is_none());
    cloud.selected.clear();
    cloud.positions[0][0] = 123.;
    preview.positions(&cloud, 0..5, |_, _| panic!("stale topology"));
    drop(publisher);
    drop(preview);
    assert!(PreviewFrame::lookup(&cloud).is_none());
}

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
fn live_preview_switches_without_revision_change() {
    use crate::live_preview::{PreviewChunk, PreviewPublisher};
    use std::sync::Arc;
    let (device, queue, mut renderer, target) = readable_renderer();
    let id = SceneNodeId(1);
    let cloud = PointCloudBuffer {
        positions: vec![[-2., -2., 0.], [2., -2., 0.], [-2., 2., 0.], [2., 2., 0.]],
        point_spacing_mm: 0.3,
        ..Default::default()
    };
    let mut publisher = PreviewPublisher::default();
    let chunk = PreviewChunk::new(
        [2, -1, 0],
        cloud.positions.clone(),
        vec![0, 1, 8, 9 | (1 << 11)],
    );
    publisher.publish(&cloud, vec![(0, Arc::new(chunk))]);
    let camera = OrbitCamera {
        orientation: [1., 0., 0., 0.],
        target: [0.; 3],
        distance: 25.,
        ..Default::default()
    };
    let mut draw = |live| {
        if live {
            renderer.sync_live_point_cloud(&device, &queue, id, &cloud);
        } else {
            renderer.sync_point_cloud(&device, &queue, id, &cloud);
        }
        let item = RenderItem {
            id,
            transform: identity_mat4(),
            is_mesh: false,
        };
        renderer.render(&device, &queue, &camera, &[item], ShadingMode::Solid, false);
        pixels(&device, &queue, &target)
    };
    let raw = draw(false);
    let live = draw(true);
    assert!(live != raw);
    assert!(live == draw(true));
    assert!(raw == draw(false));
}

#[test]
#[ignore = "requires Vulkan (including software Vulkan)"]
fn overlap_colors_match_legend_and_restore_rgb_at_same_revision() {
    use std::sync::Arc;
    let (device, queue, mut renderer, target) = readable_renderer();
    let id = SceneNodeId(2);
    let mesh = Arc::new(MeshBuffer {
        positions: vec![[-5., -5., 0.], [5., -5., 0.], [0., 5., 0.]],
        normals: vec![[0., 0., 1.]; 3],
        colors_rgba: vec![[12, 21, 245, 255]; 3],
        indices: vec![[0, 1, 2]],
        ..Default::default()
    });
    let camera = OrbitCamera {
        orientation: [1., 0., 0., 0.],
        target: [0.; 3],
        distance: 25.,
        ..Default::default()
    };
    let mut draw = |map: Option<&scan_api::OverlapMap>, mode| {
        renderer.sync_mesh_overlay(&device, id, &mesh, map);
        let item = RenderItem {
            id,
            transform: identity_mat4(),
            is_mesh: true,
        };
        renderer.render(&device, &queue, &camera, &[item], mode, false);
        let data = pixels(&device, &queue, &target);
        let center = 4 * (128 * 256 + 128);
        [data[center], data[center + 1], data[center + 2]]
    };
    let rgb = draw(None, ShadingMode::VertexColor);
    assert!(rgb[2] > rgb[0]);
    let mut map = scan_api::OverlapMap {
        seam: None,
        replayable: true,
        source_revision: 0,
        node: id,
        source: SceneNodeId(1),
        epoch: 0,
        revision: 0,
        tolerance_mm: 0.25,
        mesh: Arc::downgrade(&mesh),
        counts: [0; 3],
        classes: Default::default(),
    };
    for class in 0..=3 {
        map.classes = vec![class; 3].into();
        let pixel = draw(Some(&map), ShadingMode::ScanQuality);
        let expected = scan_api::OverlapMap::color(class);
        assert!(
            pixel.iter().zip(expected).all(|(p, e)| p.abs_diff(e) <= 1),
            "{pixel:?} != {expected:?}"
        );
    }
    assert_eq!(rgb, draw(None, ShadingMode::VertexColor));
    assert_eq!(mesh.colors_rgba, vec![[12, 21, 245, 255]; 3]);
}

#[test]
#[ignore = "requires Vulkan (including software Vulkan)"]
fn cad_grid_projects_rgb_axes_in_default_view() {
    let (device, queue, mut renderer, target) = readable_renderer();
    let camera = OrbitCamera::default();
    renderer.render(&device, &queue, &camera, &[], ShadingMode::Solid, true);
    let image = pixels(&device, &queue, &target);
    for axis in 0..3 {
        let mut point = [0.; 3];
        point[axis] = 30.;
        let [x, y] = camera
            .project_point_uv(point, 1.)
            .unwrap()
            .map(|u| (u * 256.) as usize);
        let visible = image.chunks_exact(4).enumerate().any(|(i, rgba)| {
            (i % 256).abs_diff(x) <= 2
                && (i / 256).abs_diff(y) <= 2
                && rgba[axis] > 220
                && rgba[(axis + 1) % 3] < 210
                && rgba[(axis + 2) % 3] < 210
        });
        assert!(visible, "axis {axis} missing near ({x}, {y})");
    }

    // From above, an XZ grid collapses into one row. Check both XY line families.
    let mut top = camera;
    top.set_look_at([0., 0., 260.], [0.; 3], [0., 1., 0.], 1.);
    renderer.render(&device, &queue, &top, &[], ShadingMode::Solid, true);
    let image = pixels(&device, &queue, &target);
    for point in [[40., 30., 0.], [30., 40., 0.]] {
        let [x, y] = top
            .project_point_uv(point, 1.)
            .unwrap()
            .map(|u| (u * 256.) as usize);
        assert!(image.chunks_exact(4).enumerate().any(|(i, rgba)| {
            (i % 256).abs_diff(x) <= 2 && (i / 256).abs_diff(y) <= 2 && rgba != &image[..4]
        }));
    }
}

fn readable_renderer() -> (wgpu::Device, wgpu::Queue, ViewportRenderer, wgpu::Texture) {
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
    (device, queue, renderer, target)
}

#[test]
#[ignore = "requires Vulkan (including software Vulkan)"]
fn surfel_projection_follows_the_surface_even_at_grazing_angles() {
    let (device, queue, mut renderer, target) = readable_renderer();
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

#[test]
#[ignore = "requires Vulkan (including software Vulkan)"]
fn orthographic_surfel_footprint_is_constant_at_two_depths() {
    let (device, queue, mut renderer, target) = readable_renderer();
    let camera = OrbitCamera { orthographic: true, target: [0.;3], orientation: [1.,0.,0.,0.], distance: 50., ..Default::default() };
    let id = SceneNodeId(1);
    let cloud = PointCloudBuffer { positions: vec![[0.;3]], point_spacing_mm: 1., ..Default::default() };
    renderer.sync_point_cloud(&device, &queue, id, &cloud);
    let mut draw = |depth| {
        let mut transform = identity_mat4();
        transform[3][2] = depth;
        let item = RenderItem { id, transform, is_mesh: false };
        renderer.render(&device, &queue, &camera, &[item], ShadingMode::Solid, false);
        let data = pixels(&device, &queue, &target);
        data.chunks_exact(4).filter(|p| *p != &data[..4]).count()
    };
    let near = draw(20.);
    assert!((10..500).contains(&near), "surfel pixels: {near}");
    assert_eq!(near, draw(-20.));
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
