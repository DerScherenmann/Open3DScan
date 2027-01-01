use crate::math::{add, cross, norm, scale, sub};

#[test]
fn export_weights_by_area_before_normalizing() {
    let vertices = [[0., 0., 0.], [1., 0., 0.], [0., 3., 0.], [0., 0., 4.]];
    let faces = [[0, 1, 2], [0, 3, 1]];
    let n = area_face_normals(&vertices, &faces).unwrap();
    assert_eq!(n[0], [0., 0.8, 0.6]);
    assert_eq!(n[2], [0., 0., 1.]);
    assert_eq!(n[3], [0., 1., 0.]);
}

fn unit(v: [f64; 3]) -> [f64; 3] {
    let length = norm(v);
    if length == 0. {
        [0.; 3]
    } else {
        scale(v, length.recip())
    }
}

/// One vote per incident oriented triangle, independent of area. Degenerate
/// triangles cast no vote. Zero denotes unused vertices or exact cancellation.
/// These are mesh normals, never camera observations or fusion directions.
pub fn equal_face_normals(
    vertices: &[[f32; 3]],
    triangles: &[[u32; 3]],
) -> Result<Vec<[f32; 3]>, &'static str> {
    accumulate(vertices, triangles, unit)
}

/// Sum oriented area vectors on the final topology, then normalize once.
pub fn area_face_normals(
    vertices: &[[f32; 3]],
    triangles: &[[u32; 3]],
) -> Result<Vec<[f32; 3]>, &'static str> {
    accumulate(vertices, triangles, std::convert::identity)
}

fn accumulate(
    vertices: &[[f32; 3]],
    triangles: &[[u32; 3]],
    weight: impl Fn([f64; 3]) -> [f64; 3],
) -> Result<Vec<[f32; 3]>, &'static str> {
    if !vertices.iter().flatten().all(|v| v.is_finite()) {
        return Err("non-finite mesh vertex");
    }
    let mut sums = vec![[0.; 3]; vertices.len()];
    for tri in triangles {
        if tri.iter().any(|&i| i as usize >= vertices.len()) {
            return Err("invalid mesh index");
        }
        let [a, b, c] = tri.map(|i| vertices[i as usize].map(f64::from));
        let face = weight(cross(sub(b, a), sub(c, a)));
        for &i in tri {
            let sum = &mut sums[i as usize];
            *sum = add(*sum, face);
        }
    }
    Ok(sums
        .into_iter()
        .map(|n| unit(n).map(|x| x as f32))
        .collect())
}
