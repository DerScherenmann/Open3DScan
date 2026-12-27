//! Face connectivity by shared indexed edges. A point contact is not a seam.
use scan_slam::TsdfMesh;

pub(super) struct Components {
    labels: Vec<usize>,
    main: usize,
    pub count: usize,
    pub largest: usize,
}

impl Components {
    pub fn measure(triangles: &[[u32; 3]], quads: &[[u32; 4]]) -> Self {
        let n = triangles.len() + quads.len();
        let mut labels: Vec<usize> = (0..n).collect();
        let mut sizes = vec![1usize; n];
        let mut count = n;
        let mut edges = Vec::with_capacity(triangles.len() * 3 + quads.len() * 4);
        for (i, f) in triangles
            .iter()
            .map(|f| f.as_slice())
            .chain(quads.iter().map(|f| f.as_slice()))
            .enumerate()
        {
            for (&a, &b) in f.iter().zip(f.iter().cycle().skip(1)) {
                edges.push((a.min(b), a.max(b), i));
            }
        }
        edges.sort_unstable();
        fn root(labels: &mut [usize], mut i: usize) -> usize {
            while labels[i] != i {
                labels[i] = labels[labels[i]];
                i = labels[i];
            }
            i
        }
        for pair in edges.windows(2) {
            let (a, b, i) = pair[0];
            let (c, d, j) = pair[1];
            if (a, b) != (c, d) {
                continue;
            }
            let mut u = root(&mut labels, i);
            let mut v = root(&mut labels, j);
            if u == v {
                continue;
            }
            if sizes[u] < sizes[v] {
                std::mem::swap(&mut u, &mut v);
            }
            labels[v] = u;
            sizes[u] += sizes[v];
            sizes[v] = 0;
            count -= 1;
        }
        for i in 0..n {
            labels[i] = root(&mut labels, i);
        }
        let (main, largest) = sizes
            .into_iter()
            .enumerate()
            .max_by_key(|&(_, s)| s)
            .unwrap_or_default();
        Self {
            labels,
            main,
            count,
            largest,
        }
    }

    pub fn select_main(&self, mesh: &mut TsdfMesh) -> Result<(), String> {
        // Never turn a shattered reconstruction into an apparent success by
        // keeping a tiny fragment. Only a clear majority may be isolated.
        if self.largest == 0 || self.largest < self.labels.len() - self.labels.len() / 5 {
            return Err(format!(
                "Keine eindeutige Hauptfläche: {} Teile, größtes {} von {} Flächen. Fusion aus dem Ausgangsscan neu berechnen oder alle Teile behalten.",
                self.count,
                self.largest,
                self.labels.len()
            ));
        }
        if self.count > 1 {
            let mut labels = self.labels.iter();
            mesh.indices.retain(|_| labels.next() == Some(&self.main));
            mesh.quads.retain(|_| labels.next() == Some(&self.main));
            let mut remap = vec![0; mesh.vertices.len()];
            super::super::sources::compact_vertices(mesh, &mut remap);
        }
        Ok(())
    }
}

#[test]
fn connectivity_does_not_merge_point_contacts_or_discard_peer_parts() {
    let mut m = TsdfMesh {
        vertices: vec![[0.; 3]; 10],
        indices: vec![[0, 1, 2], [2, 3, 4]],
        ..Default::default()
    };
    let parts = Components::measure(&m.indices, &m.quads);
    assert_eq!(parts.count, 2);
    assert!(parts.select_main(&mut m).is_err());
    m.quads = vec![[3, 4, 5, 6], [5, 6, 7, 8], [7, 8, 9, 3]];
    let parts = Components::measure(&m.indices, &m.quads);
    assert_eq!(parts.largest, 4);
    parts.select_main(&mut m).unwrap();
    assert_eq!(m.vertices.len(), 8);
    assert_eq!(m.indices, [[0, 1, 2]]);
    assert_eq!(m.quads[2], [5, 6, 7, 1]);
}
