use super::{Result, TsdfMesh};

type V = [f32; 3];
fn sub(a: V, b: V) -> V { std::array::from_fn(|i| a[i] - b[i]) }
fn dot(a: V, b: V) -> f32 { a[0]*b[0]+a[1]*b[1]+a[2]*b[2] }
fn face([a,b,c]: [V;3]) -> V {
    let [x,y,z] = sub(b,a);
    let [u,v,w] = sub(c,a);
    [y*w-z*v, z*u-x*w, x*v-y*u]
}

// Only consume paired Surface Nets triangles. Ignore the arbitrary diagonal.
#[derive(Clone, Default)]
struct Ring {
    edges: [(u32,u8); 6],
    locked: bool,
}
impl Ring {
    fn add(&mut self, id: u32) {
        for (j,count) in &mut self.edges {
            if *count == 0 || *j == id {
                *j = id;
                *count = count.saturating_add(1);
                return;
            }
        }
        self.locked = true;
    }
}

pub(super) fn place(m: &mut TsdfMesh, h: f32, available: u64) -> Result<usize> {
    let len = m.vertices.len();
    if (len as u64).saturating_mul(size_of::<(Ring,V)>() as u64) > available {
        return Err("insufficient tangent placement budget".into());
    }
    if len != m.normals.len() || !m.indices.len().is_multiple_of(2) {
        return Err("expected paired triangles and vertex normals".into());
    }
    let mut rings = vec![Ring::default(); len];
    for pair in m.indices.chunks_exact(2) {
        let [a,b,c] = pair[0];
        let [d,e,f] = pair[1];
        let quad = match (a == d, c == e, b == f) {
            (true,true,false) => [a,b,c,f],
            (true,false,true) => [a,e,b,c],
            _ => return Err("unexpected Surface Nets triangle order".into()),
        };
        for k in 0..4 {
            let r = rings.get_mut(quad[k] as usize).ok_or("invalid vertex")?;
            r.add(quad[(k+1)%4]);
            r.add(quad[(k+3)%4]);
        }
    }
    let mut next = m.vertices.clone();
    'vertex: for (i,r) in rings.iter().enumerate() {
        let n = m.normals[i];
        if r.locked || !(0.999..=1.001).contains(&dot(n,n)) { continue; }
        let mut sum = [0.;3];
        let mut degree = 0;
        let mut bound = 0.18*h;
        for &(j,count) in &r.edges {
            if count == 0 { break; }
            let j = j as usize;
            let delta = sub(m.vertices[j],m.vertices[i]);
            if count != 2 || dot(n,m.normals[j]) < 0.97 || dot(delta,n).abs() > 0.1*h {
                continue 'vertex;
            }
            bound = bound.min(0.2*dot(delta,delta).sqrt());
            sum = sub(sum,delta);
            degree += 1;
        }
        if degree < 3 { continue; }
        let tangent = sub(sum,n.map(|x| x * dot(sum,n)/dot(n,n)));
        let length = dot(tangent,tangent).sqrt();
        if length > 0. {
            let scale = (1./degree as f32).min(bound/length);
            next[i] = sub(m.vertices[i], tangent.map(|x| x*scale));
        }
    }
    for tri in &m.indices {
        let before = tri.map(|i| m.vertices[i as usize]);
        let after = tri.map(|i| next[i as usize]);
        if before != after && dot(face(before),face(after)) <= 0. {
            return Err("tangent placement would fold a triangle".into());
        }
    }
    let moved = next.iter().zip(&m.vertices).filter(|(a,b)| a!=b).count();
    m.vertices = next;
    Ok(moved)
}

#[test]
fn tilted_patch_preserves_boundary_height_and_crease() {
    let mut m = TsdfMesh::default();
    for i in 0..9 {
        let x = if i == 4 { 0.7 } else { (i % 3) as f32 };
        m.vertices.push([x, (i / 3) as f32, x * 0.5]);
        m.normals.push([-0.4472136, 0., 0.8944272]);
    }
    for i in [0, 1, 3, 4] {
        m.indices.extend([[i, i+1, i+4], [i, i+4, i+3]]);
    }
    let original = m.clone();
    assert_eq!(place(&mut m, 1., 4096).unwrap(), 1);
    let [x, _, z] = m.vertices[4];
    assert!(x > 0.7 && x < 1. && (z-x*0.5).abs() < 1e-6);
    m.vertices[4] = original.vertices[4];
    assert_eq!(m.vertices, original.vertices);
    m.normals[1] = [0.,1.,0.];
    assert_eq!(place(&mut m, 1., 4096).unwrap(), 0);
    assert!(place(&mut m, 1., 0).is_err());
}
