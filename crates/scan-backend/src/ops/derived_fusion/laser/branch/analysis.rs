use super::*;
use scan_geom::gauss_fit::{self, Plane, ResidualStats};
use scan_slam::WeightingMode;

type V = [f64; 3];
type Cell = ([i64; 3], [i8; 3]);
impl Branch {
    pub fn select(&self, mut keep: impl FnMut(V) -> bool) -> Self {
        let mut b = self.clone();
        for f in &mut b.data {
            f.keep
                .retain(|&i| keep(f.pose.transform_point(f.points[i])));
        }
        b
    }
    fn base(&self, s: f64) -> f64 {
        self.policy.bounded_weight(s, None)
    }
    // Split by oriented normal before balancing local sampling density. Each
    // frame owns one weight budget per cell, shared across its original hits.
    fn balanced(&self) -> Vec<(Cell, V, f64)> {
        let mut out = vec![];
        let h = f64::from(self.voxel);
        for f in &self.data {
            let start = out.len();
            let mut counts = BTreeMap::<Cell, usize>::new();
            for o in f.hits() {
                let key = (
                    o.position_mm.map(|v| (v / h).floor() as i64),
                    o.unit_normal.map(|x| (x * 3.).round() as i8),
                );
                *counts.entry(key).or_default() += 1;
                out.push((key, o.position_mm, self.base(o.sigma_mm)));
            }
            for (key, _, w) in &mut out[start..] {
                *w /= counts[key] as f64;
            }
        }
        out
    }
    /// Derived display representatives, not inputs to metrology or re-fusion.
    pub fn reduced(&self) -> Vec<V> {
        let mut cells = BTreeMap::<Cell, (V, f64)>::new();
        for (key, p, w) in self.balanced() {
            let (sum, total) = cells.entry(key).or_default();
            *sum = add(*sum, scale(p, w));
            *total += w;
        }
        cells.values().map(|&(s, w)| scale(s, 1. / w)).collect()
    }
    pub fn plane(&self) -> Result<(Plane, ResidualStats), String> {
        let (p, w): (Vec<_>, Vec<_>) = self.balanced().into_iter().map(|(_, p, w)| (p, w)).unzip();
        let n = u32::try_from(p.len()).map_err(|_| "point index overflow")?;
        gauss_fit::fit_plane_weighted(&p, &(0..n).collect::<Vec<_>>(), &w)
            .map_err(|e| format!("{e:?}"))
    }
    /// Weighted RMS to n·x = offset in mm; this is not physical accuracy.
    pub fn deviation(&self, n: V, offset: f64) -> Option<f64> {
        if !offset.is_finite() || !norm(n).is_finite() || (norm(n) - 1.).abs() > 1e-8 {
            return None;
        }
        let (mut ss, mut sum) = (0., 0.);
        for (_, p, w) in self.balanced() {
            ss += w * (dot(p, n) - offset).powi(2);
            sum += w;
        }
        (sum > 0. && ss.is_finite()).then(|| (ss / sum).sqrt())
    }
    /// Joint anchored point-landmark adjustment by block Gauss-Seidel. Only
    /// externally verified point identities, NOT nearest neighbors on planes.
    /// Endpoints are (frame index, original point index), including after cuts.
    pub fn register_and_refuse(
        &self,
        matches: &[[(usize, usize); 2]],
        gate_mm: f64,
    ) -> Result<(Self, TsdfVolume, SplatReport), String> {
        if self.frames() < 2 || !gate_mm.is_finite() || gate_mm <= 0. {
            return Err("invalid registration domain".into());
        }
        let mut edges = vec![vec![]; self.frames()];
        let mut seen = HashSet::new();
        for &[(a, i), (b, j)] in matches {
            if a == b
                || a >= edges.len()
                || b >= edges.len()
                || self.data[a].keep.binary_search(&i).is_err()
                || self.data[b].keep.binary_search(&j).is_err()
            {
                return Err("invalid or masked correspondence".into());
            }
            if !seen.insert((a, i, b)) || !seen.insert((b, j, a)) {
                return Err("duplicate correspondence".into());
            }
            edges[a].push((i, b, j));
            edges[b].push((j, a, i));
        }
        // A zero-influence Tukey edge cannot anchor an otherwise free component.
        let anchored = |branch: &Self| {
            let mut connected = HashSet::from([0]);
            let mut stack = vec![0];
            while let Some(a) = stack.pop() {
                for &(i, b, j) in &edges[a] {
                    if connected.contains(&b) {
                        continue;
                    }
                    if let WeightingMode::Tukey { c_mm } = branch.policy.mode {
                        let (src, dst) = (&branch.data[a], &branch.data[b]);
                        let p = src.pose.transform_point(src.points[i]);
                        let q = dst.pose.transform_point(dst.points[j]);
                        if norm(sub(q, p)) >= f64::from(c_mm) {
                            continue;
                        }
                    }
                    connected.insert(b);
                    stack.push(b);
                }
            }
            if connected.len() != edges.len() {
                return Err("unanchored component");
            }
            Ok(())
        };
        anchored(self)?;
        let mut result = self.clone();
        for _ in 0..100 {
            let mut change: f64 = 0.;
            for (a, links) in edges.iter().enumerate().skip(1) {
                let src = &result.data[a];
                let center = scale(
                    links.iter().fold([0.; 3], |sum, &(i, _, _)| {
                        add(sum, src.pose.transform_point(src.points[i]))
                    }),
                    1. / links.len() as f64,
                );
                let mut lhs = [[0.; 6]; 6];
                let mut rhs = [0.; 6];
                for &(i, b, j) in links {
                    let dst = &result.data[b];
                    let p = src.pose.transform_point(src.points[i]);
                    let q = dst.pose.transform_point(dst.points[j]);
                    let d = sub(q, p);
                    let r = norm(d);
                    if r > gate_mm
                        || dot(
                            src.pose.transform_normal(src.normals[i]),
                            dst.pose.transform_normal(dst.normals[j]),
                        ) < 0.8
                    {
                        return Err("inconsistent landmark".into());
                    }
                    let factor = match self.policy.mode {
                        WeightingMode::Huber { delta_mm } => {
                            f64::from(delta_mm) / r.max(delta_mm.into())
                        }
                        WeightingMode::Tukey { c_mm } => {
                            (1. - (r / f64::from(c_mm)).powi(2)).max(0.).powi(2)
                        }
                        WeightingMode::Uniform => 1.,
                    };
                    let u = self.base(src.sigma[i].into());
                    let v = self.base(dst.sigma[j].into());
                    let w = factor * u * v / (u + v);
                    let [x, y, z] = sub(p, center);
                    let rows = [
                        [1., 0., 0., 0., z, -y],
                        [0., 1., 0., -z, 0., x],
                        [0., 0., 1., y, -x, 0.],
                    ];
                    for (row, e) in rows.iter().zip(d) {
                        for m in 0..6 {
                            rhs[m] += w * row[m] * e;
                            for n in 0..6 {
                                lhs[m][n] += w * row[m] * row[n];
                            }
                        }
                    }
                }
                let [x, y, z, u, v, w] =
                    solve_linear(lhs, rhs).ok_or("underconstrained registration")?;
                let r = exp_so3([u, v, w]);
                let t = add([x, y, z], sub(center, mat3_mul_vec(&r, center)));
                let pose = Pose3 { r, t }.compose(&src.pose);
                if !valid(pose) {
                    return Err("non-rigid update".into());
                }
                change = change.max(norm([x, y, z])).max(norm([u, v, w]));
                result.data[a].pose = pose;
            }
            anchored(&result)?;
            if change < 1e-9 {
                let (field, stats) = result.fixed()?;
                return Ok((result, field, stats));
            }
        }
        Err("registration did not converge".into())
    }
}

#[test]
fn rejected_bridge_cannot_anchor_a_rigid_subgraph() {
    let mut branch = Branch {
        data: vec![],
        voxel: 1.,
        policy: FusionWeighting {
            mode: WeightingMode::Tukey { c_mm: 0.1 },
            sigma_ref_mm: 0.05,
            sigma_floor_mm2: 0.0001,
        },
    };
    for (i, z) in [0., 0.4, 0.4].into_iter().enumerate() {
        branch.data.push(Frame {
            raw: [i as u8; 32],
            digest: [i as u8; 32],
            validation: "synthetic".into(),
            points: Arc::new([[0., 0., z], [1., 0., z], [0., 1., z]]),
            normals: Arc::new([[0., 0., 1.]; 3]),
            views: Arc::new([[0., 0., 1.]; 3]),
            sigma: Arc::new([0.05; 3]),
            pose: Pose3::identity(),
            keep: vec![0, 1, 2],
        });
    }
    let pairs: Vec<_> = (0..2)
        .flat_map(|a| (0..3).map(move |i| [(a, i), (a + 1, i)]))
        .collect();
    assert!(branch.register_and_refuse(&pairs, 0.5).is_err());
}
