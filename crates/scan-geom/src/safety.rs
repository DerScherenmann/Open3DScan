//! Bounded offline geometry checks against the immutable extracted surface.
//! No face deletion: callers must retry a stage or restore its input wholesale.
use crate::RepairMesh;

#[derive(Debug, Clone, Copy, Default)]
pub struct GeometryMetrics {
    pub vertices: usize,
    pub faces: usize,
    pub invalid: usize,
    pub degenerate: usize,
    pub max_edge_mm: f32,
    pub max_aspect: f32,
    pub max_support_distance_mm: f32,
}
fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    std::array::from_fn(|k| a[k] - b[k])
}
fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}
fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn tris(m: &RepairMesh) -> Vec<[u32; 3]> {
    m.tri_faces
        .iter()
        .copied()
        .chain(
            m.quad_faces
                .iter()
                .flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]]),
        )
        .collect()
}
pub fn geometry_metrics(m: &RepairMesh) -> GeometryMetrics {
    let mut r = GeometryMetrics {
        vertices: m.positions.len(),
        faces: m.face_count(),
        ..Default::default()
    };
    r.invalid = m
        .positions
        .iter()
        .filter(|p| p.iter().any(|v| !v.is_finite()))
        .count();
    for t in tris(m) {
        if t.iter().any(|&i| i as usize >= m.positions.len()) {
            r.invalid += 1;
            continue;
        }
        let [a, b, c] = t.map(|i| m.positions[i as usize]);
        let e = [
            dot(sub(a, b), sub(a, b)),
            dot(sub(b, c), sub(b, c)),
            dot(sub(c, a), sub(c, a)),
        ];
        let max = e.into_iter().fold(0.0f32, f32::max);
        let area2 = dot(cross(sub(b, a), sub(c, a)), cross(sub(b, a), sub(c, a))).sqrt();
        if !area2.is_finite() {
            r.invalid += 1;
        } else if area2 <= max * 1e-8 || max == 0.0 {
            r.degenerate += 1;
        }
        r.max_edge_mm = r.max_edge_mm.max(max.sqrt());
        r.max_aspect = r.max_aspect.max(max / area2.max(f32::MIN_POSITIVE));
    }
    r
}

// Exact closest point to a triangle, including its boundary (Ericson regions).
fn triangle_distance2(p: [f32; 3], t: [[f32; 3]; 3]) -> f32 {
    let [a, b, c] = t;
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return dot(ap, ap);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return dot(bp, bp);
    }
    let vc = d1 * d4 - d3 * d2;
    let q = if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        std::array::from_fn(|k| a[k] + v * ab[k])
    } else {
        let cp = sub(p, c);
        let d5 = dot(ab, cp);
        let d6 = dot(ac, cp);
        if d6 >= 0.0 && d5 <= d6 {
            return dot(cp, cp);
        }
        let vb = d5 * d2 - d1 * d6;
        if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
            let w = d2 / (d2 - d6);
            std::array::from_fn(|k| a[k] + w * ac[k])
        } else {
            let va = d3 * d6 - d5 * d4;
            if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
                let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                std::array::from_fn(|k| b[k] + w * (c[k] - b[k]))
            } else {
                let inv = 1.0 / (va + vb + vc);
                let v = vb * inv;
                let w = vc * inv;
                std::array::from_fn(|k| a[k] + v * ab[k] + w * ac[k])
            }
        }
    };
    dot(sub(p, q), sub(p, q))
}
struct Node {
    lo: [f32; 3],
    hi: [f32; 3],
    children: Option<(Box<Node>, Box<Node>)>,
    triangles: Vec<[[f32; 3]; 3]>,
}
impl Node {
    fn build(
        mut ts: Vec<[[f32; 3]; 3]>,
        checkpoint: &impl Fn() -> Result<(), String>,
    ) -> Result<Self, String> {
        checkpoint()?;
        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        for p in ts.iter().flatten() {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let children = if ts.len() > 12 {
            let axis = (0..3)
                .max_by(|&a, &b| (hi[a] - lo[a]).total_cmp(&(hi[b] - lo[b])))
                .unwrap();
            ts.sort_unstable_by(|a, b| {
                a.iter()
                    .map(|p| p[axis])
                    .sum::<f32>()
                    .total_cmp(&b.iter().map(|p| p[axis]).sum::<f32>())
            });
            let right = ts.split_off(ts.len() / 2);
            Some((
                Box::new(Self::build(std::mem::take(&mut ts), checkpoint)?),
                Box::new(Self::build(right, checkpoint)?),
            ))
        } else {
            None
        };
        Ok(Self {
            lo,
            hi,
            children,
            triangles: ts,
        })
    }
    fn distance_bound2(&self, p: [f32; 3]) -> f32 {
        (0..3)
            .map(|k| (self.lo[k] - p[k]).max(0.0).max(p[k] - self.hi[k]).powi(2))
            .sum()
    }
    fn query(&self, p: [f32; 3], best: &mut f32, normal: &mut [f32; 3]) {
        if self.distance_bound2(p) > *best {
            return;
        }
        if let Some((a, b)) = &self.children {
            // Tighten the exact upper bound in the nearer subtree first. Fixed
            // left-to-right traversal can visit every triangle for each sample
            // when the nearest surface is at the far end of the ordered mesh.
            let (near, far) = if a.distance_bound2(p) <= b.distance_bound2(p) {
                (a, b)
            } else {
                (b, a)
            };
            near.query(p, best, normal);
            far.query(p, best, normal);
        } else {
            for &t in &self.triangles {
                #[cfg(test)]
                tests::TRIANGLE_TESTS.with(|count| count.set(count.get() + 1));
                let d = triangle_distance2(p, t);
                if d < *best {
                    *best = d;
                    *normal = cross(sub(t[1], t[0]), sub(t[2], t[0]));
                }
            }
        }
    }
}
pub struct SurfaceReference {
    root: Node,
}
impl SurfaceReference {
    pub fn new(m: &RepairMesh) -> Self {
        Self::try_new(m, &|| Ok(())).expect("unconditional reference construction")
    }
    pub fn try_new(
        m: &RepairMesh,
        checkpoint: &impl Fn() -> Result<(), String>,
    ) -> Result<Self, String> {
        checkpoint()?;
        Ok(Self {
            root: Node::build(
                tris(m)
                    .into_iter()
                    .map(|t| t.map(|i| m.positions[i as usize]))
                    .collect(),
                checkpoint,
            )?,
        })
    }
    pub fn distance(&self, p: [f32; 3]) -> f32 {
        let mut d = f32::INFINITY;
        self.root.query(p, &mut d, &mut [0.0; 3]);
        d.sqrt()
    }
    fn normal(&self, p: [f32; 3]) -> [f32; 3] {
        let mut d = f32::INFINITY;
        let mut normal = [0.0; 3];
        self.root.query(p, &mut d, &mut normal);
        normal
    }
    /// A finite sampling guard, NOT a proof of Hausdorff distance or absence of
    /// self-intersection. Samples vertices, edge interiors and triangle interiors.
    pub fn max_sample_distance(&self, m: &RepairMesh) -> f32 {
        self.sample_distance_until(m, f32::INFINITY, &|| Ok(()))
            .expect("unconditional sampling")
    }
    // On rejection a single witness beyond the budget is sufficient. Successful
    // checks still visit every sample; the acceptance criterion is unchanged.
    fn sample_distance_until(
        &self,
        m: &RepairMesh,
        limit: f32,
        checkpoint: &impl Fn() -> Result<(), String>,
    ) -> Result<f32, String> {
        let mut max = 0.0f32;
        for t in tris(m) {
            checkpoint()?;
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            for i in 0..=4 {
                for j in 0..=4 - i {
                    let p = std::array::from_fn(|k| {
                        a[k] + (b[k] - a[k]) * i as f32 / 4.0 + (c[k] - a[k]) * j as f32 / 4.0
                    });
                    max = max.max(self.distance(p));
                    if max > limit {
                        return Ok(max);
                    }
                }
            }
        }
        Ok(max)
    }
}

pub fn validate_stage(
    original: &RepairMesh,
    before: &RepairMesh,
    after: &RepairMesh,
    budget: f32,
    fill: bool,
) -> Result<GeometryMetrics, String> {
    validate_stage_with_checkpoint(original, before, after, budget, fill, || Ok(()))
}

pub fn validate_stage_with_checkpoint(
    original: &RepairMesh,
    before: &RepairMesh,
    after: &RepairMesh,
    budget: f32,
    fill: bool,
    checkpoint: impl Fn() -> Result<(), String>,
) -> Result<GeometryMetrics, String> {
    checkpoint()?;
    let mut metrics = geometry_metrics(after);
    let prior = geometry_metrics(before);
    if metrics.max_aspect > prior.max_aspect.mul_add(4.0, 0.0).max(50.0) {
        return Err(format!(
            "new sliver aspect {:.2} (prior {:.2})",
            metrics.max_aspect, prior.max_aspect
        ));
    }
    if metrics.invalid > 0 || metrics.degenerate > prior.degenerate || after.face_count() == 0 {
        return Err(format!(
            "invalid={}, degenerate={}, faces={}",
            metrics.invalid, metrics.degenerate, metrics.faces
        ));
    }
    if fill {
        // Explicit inferred geometry: permit bounded unsupported holes, but not
        // exterior caps coincident with an already observed sheet or huge fans.
        let reference = SurfaceReference::try_new(before, &checkpoint)?;
        let scale =
            crate::mean_edge_length(&before.positions, &before.tri_faces, &before.quad_faces)
                .max(0.001);
        for t in &after.tri_faces[before.tri_faces.len()..] {
            checkpoint()?;
            let [a, b, c] = t.map(|i| after.positions[i as usize]);
            let center = std::array::from_fn(|k| (a[k] + b[k] + c[k]) / 3.0);
            let max_edge = [(a, b), (b, c), (c, a)]
                .into_iter()
                .map(|(a, b)| dot(sub(a, b), sub(a, b)).sqrt())
                .fold(0.0f32, f32::max);
            if max_edge > 4.0 * scale || reference.distance(center) < scale * 1e-4 {
                return Err(format!(
                    "inferred fan exceeds local 4-edge bound or overlaps observed surface (edge={max_edge:.3} mm)"
                ));
            }
        }
    } else {
        let reference = SurfaceReference::try_new(original, &checkpoint)?;
        metrics.max_support_distance_mm =
            reference.sample_distance_until(after, budget, &checkpoint)?;
        if metrics.max_support_distance_mm > budget {
            return Err(format!(
                "surface displacement witness {:.4} mm exceeds {budget:.4} mm",
                metrics.max_support_distance_mm
            ));
        }
        // Check the reverse direction too: disappearing thin features/gaps are
        // invisible to a one-sided vertex-only deviation metric.
        let reverse = SurfaceReference::try_new(after, &checkpoint)?.sample_distance_until(
            original,
            budget,
            &checkpoint,
        )?;
        if metrics.max_support_distance_mm > budget || reverse > budget {
            return Err(format!(
                "surface displacement {:.4}/{reverse:.4} mm exceeds {budget:.4} mm",
                metrics.max_support_distance_mm
            ));
        }
        for t in tris(after) {
            checkpoint()?;
            let [a, b, c] = t.map(|i| after.positions[i as usize]);
            let center = std::array::from_fn(|k| (a[k] + b[k] + c[k]) / 3.0);
            let na = cross(sub(b, a), sub(c, a));
            if dot(na, reference.normal(center)) < 0.0 {
                return Err("retriangulated face orientation reversed".into());
            }
        }
        if tris(before) == tris(after) {
            for (old, new) in tris(before).iter().zip(tris(after)) {
                checkpoint()?;
                let [a, b, c] = old.map(|i| before.positions[i as usize]);
                let na = cross(sub(b, a), sub(c, a));
                let [a, b, c] = new.map(|i| after.positions[i as usize]);
                if dot(na, cross(sub(b, a), sub(c, a))) <= 0.0 {
                    return Err("face orientation reversed".into());
                }
            }
        }
    }
    Ok(metrics)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    thread_local! {
        pub(super) static TRIANGLE_TESTS: Cell<usize> = const { Cell::new(0) };
    }

    fn separated_faces() -> RepairMesh {
        let mut mesh = RepairMesh::default();
        for i in 0..2048u32 {
            let x = i as f32 * 4.0;
            mesh.positions
                .extend([[x, 0.0, 0.0], [x, 1.0, 0.0], [x, 0.0, 1.0]]);
            mesh.tri_faces.push([i * 3, i * 3 + 1, i * 3 + 2]);
        }
        mesh
    }

    #[test]
    fn nearest_surface_query_prunes_far_subtrees_without_scanning_mesh() {
        let mesh = separated_faces();
        let reference = SurfaceReference::new(&mesh);
        TRIANGLE_TESTS.with(|count| count.set(0));
        let distance = reference.distance([2047.0 * 4.0 + 1.0, 0.2, 0.2]);
        let visited = TRIANGLE_TESTS.with(Cell::get);
        assert!((distance - 1.0).abs() < 1e-6);
        eprintln!(
            "nearest query: {visited} triangle tests for {} triangles",
            mesh.tri_faces.len()
        );
        assert!(
            visited <= 24,
            "nearest query scanned {visited} triangles instead of pruning distant nodes"
        );
    }

    #[test]
    fn accelerated_nearest_surface_matches_exhaustive_distances() {
        let mesh = separated_faces();
        let reference = SurfaceReference::new(&mesh);
        for i in 0..40u32 {
            let p = [
                i as f32 * 211.7 - 17.0,
                (i % 7) as f32 * 0.31,
                (i % 5) as f32 * -0.17,
            ];
            let expected = mesh
                .tri_faces
                .iter()
                .map(|&t| triangle_distance2(p, t.map(|j| mesh.positions[j as usize])))
                .fold(f32::INFINITY, f32::min)
                .sqrt();
            let actual = reference.distance(p);
            assert!(
                (actual - expected).abs() < 1e-5,
                "{p:?}: {actual} != {expected}"
            );
        }
    }

    #[test]
    fn cancellation_interrupts_surface_sampling() {
        let mesh = separated_faces();
        TRIANGLE_TESTS.set(0);
        let checkpoint = || {
            if TRIANGLE_TESTS.get() > 0 {
                Err(String::from("stop"))
            } else {
                Ok(())
            }
        };
        let result = validate_stage_with_checkpoint(&mesh, &mesh, &mesh, 1., false, checkpoint);
        assert_eq!(result.unwrap_err(), "stop");
        assert!(TRIANGLE_TESTS.get() < mesh.face_count() * 15);
    }

    #[test]
    fn unsafe_stage_stops_sampling_after_first_excess_displacement() {
        let original = separated_faces();
        let mut candidate = original.clone();
        for p in &mut candidate.positions {
            p[0] += 1.0;
        }
        TRIANGLE_TESTS.with(|count| count.set(0));
        let result = validate_stage(&original, &original, &candidate, 0.1, false);
        assert!(result.unwrap_err().contains("surface displacement"));
        let visited = TRIANGLE_TESTS.with(Cell::get);
        eprintln!("unsafe candidate: {visited} triangle tests");
        assert!(
            visited <= 128,
            "already unsafe stage kept sampling: {visited} triangle tests"
        );
    }
}
