use scan_api::{MeshBuffer, PaintPlan, PaintRegion, PaintStroke};

#[test]
fn exact_selection_cannot_expand_into_adjacent_vertices() {
    let mut mesh = MeshBuffer {
        positions: vec![[0.; 3], [0.01, 0., 0.], [0., 0.01, 0.]],
        normals: vec![[0., 0., 1.]; 3],
        indices: vec![[0, 1, 2]],
        ..Default::default()
    };
    let plan = PaintPlan {
        iterations: 1,
        regions: vec![PaintRegion {
            detail_mm: None,
            name: "Lasso".into(),
            protect: true,
            strokes: vec![PaintStroke {
                radius_mm: 0.,
                erase: false,
                samples: vec![(mesh.positions[0], mesh.normals[0])],
            }],
        }],
    };
    assert_eq!(plan.resolve(&mesh), (vec![Some(0), None, None], true));
    mesh.positions.swap(0, 1);
    assert_eq!(plan.resolve(&mesh), (vec![None, Some(0), None], true));
    mesh.positions[1][0] = 1.;
    assert!(!plan.resolve(&mesh).1);
}

#[test]
fn paint_stays_on_connected_surface_and_erasing_reveals_previous_layer() {
    let mesh = MeshBuffer {
        positions: vec![
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., -0.1],
            [1., 0., -0.1],
            [0., 1., -0.1],
        ],
        indices: vec![[0, 1, 2], [3, 4, 5]],
        normals: vec![[0., 0., 1.]; 6],
        ..Default::default()
    };
    let stroke = PaintStroke {
        radius_mm: 1.5,
        samples: vec![([0.; 3], [0., 0., 1.])],
        erase: false,
    };
    let region = PaintRegion {
        detail_mm: None,
        name: "A".into(),
        protect: true,
        strokes: vec![stroke.clone()],
    };
    let mut plan = PaintPlan {
        iterations: 2,
        regions: vec![region.clone(), region],
    };
    assert_eq!(
        plan.mask(&mesh),
        [Some(1), Some(1), Some(1), None, None, None]
    );
    plan.regions[1].strokes.push(PaintStroke {
        erase: true,
        radius_mm: 0.2,
        ..stroke
    });
    assert_eq!(
        plan.mask(&mesh),
        [Some(0), Some(1), Some(1), None, None, None]
    );
}
