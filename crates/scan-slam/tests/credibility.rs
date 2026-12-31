use scan_slam::credibility::{clip, diffuse};

const F: [[u32; 3]; 2] = [[0, 1, 2], [2, 1, 3]];
const P: [[f32; 3]; 4] = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [1., 1., 0.]];

#[test]
fn deep_component_paths_resolve_to_the_final_root() {
    let order = [0, 2, 4, 6, 8, 10, 12, 14, 1, 5, 9, 13, 3, 11, 7];
    let f = order.map(|i| [i, i + 1, i + 2]);
    assert_eq!(scan_slam::credibility::face_counts(&f), [15; 15]);
}

#[test]
fn touching_at_one_point_does_not_connect_islands() {
    let f = [[0, 1, 2], [2, 1, 3], [3, 4, 5]];
    assert_eq!(scan_slam::credibility::face_counts(&f), [2, 2, 1]);
}

#[test]
fn shared_edge_counts_once_per_incident_face() {
    let scores = diffuse(&[0., 1., 0., 0.], &F, 1).unwrap();
    assert_eq!(scores, [1. / 3., 0.2, 0.4, 1. / 3.]);
    assert_eq!(diffuse(&[1.; 4], &F, 5).unwrap(), [1.; 4]);
}

#[test]
fn quad_diagonal_follows_winding_not_start_index() {
    for face in [[0, 1, 2], [1, 2, 0], [2, 0, 1], [0, 2, 1]] {
        let mesh = clip(&P, &[face], &[0., 1., 1., 0.], 0.5).unwrap();
        let low = face.iter().position(|&i| i == 0).unwrap();
        let first = face[(low + 1) % 3];
        let last = face[(low + 2) % 3];
        assert_eq!(mesh.faces.len(), 2);
        for tri in mesh.faces {
            let edges = tri.map(|i| mesh.origins[i as usize]);
            assert!(edges.contains(&[0, first]) && edges.contains(&[last, last]));
        }
    }
}

#[test]
fn cuts_have_shared_indices_positive_winding_and_no_input_edits() {
    let points = P;
    let result = clip(&points, &F, &[0., 1., 0., 1.], 0.5).unwrap();
    assert_eq!(points, P);
    assert_eq!(result.vertices.len(), 5);
    assert_eq!(result.faces.len(), 3);
    assert_eq!(result.origins.iter().filter(|e| e[0] != e[1]).count(), 3);
    let mut area = 0.;
    for tri in result.faces {
        let [a, b, c] = tri.map(|i| result.vertices[i as usize]);
        let twice = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
        assert!(twice > 0.);
        area += twice / 2.;
    }
    assert_eq!(area, 0.5);
}

#[test]
fn threshold_vertices_are_not_duplicated_or_emitted_as_zero_area_faces() {
    let edge = clip(&P, &F, &[0., 0.5, 0.5, 0.], 0.5).unwrap();
    assert!(edge.faces.is_empty());
    assert_eq!(clip(&P, &F, &[1.; 4], 1.).unwrap().faces.len(), 2);
    assert!(clip(&P, &F, &[f32::NAN; 4], 0.).is_err());
    assert!(diffuse(&[1.; 3], &F, 5).is_err());
}
