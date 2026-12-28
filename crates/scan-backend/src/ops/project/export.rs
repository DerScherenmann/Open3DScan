//! Conservative, export-only recognition of a detached reflective layer. A marker
//! position alone is never evidence: TSDF hole infill and real surfaces can both
//! pass through the disc. Mesh topology and scene buffers are never edited.
use super::*;
use scan_slam::math::{cross, dot, norm, normalize, sub};
use std::collections::HashMap;

type Vec3 = [f64; 3];

struct Disc {
    center: Vec3,
    normal: Vec3,
    u: Vec3,
    v: Vec3,
    radius: f64,
    top: u64,
    backing: u64,
    rim: u8,
    surround: u8,
    low: f64,
    high: f64,
    rejected: bool,
    indices: Vec<usize>,
}

impl Disc {
    fn new(m: &DetectedMarker) -> Option<Self> {
        let n = m.normal.map(f64::from);
        if !matches!(m.diameter_mm, 3.0 | 6.0)
            || !(0.99..=1.01).contains(&norm(n))
            || !m.position_mm.into_iter().all(f32::is_finite)
        {
            return None;
        }
        let normal = normalize(n);
        let axis = if normal[0].abs() < 0.8 {
            [1., 0., 0.]
        } else {
            [0., 1., 0.]
        };
        let u = normalize(cross(normal, axis));
        Some(Self {
            center: m.position_mm.map(f64::from),
            normal,
            u,
            v: cross(normal, u),
            radius: f64::from(m.diameter_mm) * 0.5,
            top: 0,
            backing: 0,
            rim: 0,
            surround: 0,
            low: f64::INFINITY,
            high: f64::NEG_INFINITY,
            rejected: false,
            indices: Vec::new(),
        })
    }

    fn observe(&mut self, i: usize, p: Vec3, normal: Option<[f32; 3]>) {
        if self.rejected {
            return;
        }
        let d = sub(p, self.center);
        let h = dot(d, self.normal);
        if !(-0.75..=0.25).contains(&h) {
            return;
        }
        let (x, y) = (dot(d, self.u), dot(d, self.v));
        let r = x.hypot(y);
        if r > self.radius + 0.6 {
            return;
        }
        // Two parallel layers separated by clear air. Reject bridges, relief,
        // tangent continuation and even a single conflicting surface normal.
        if normal
            .is_some_and(|n| !(0.95..=1.01).contains(&dot(n.map(f64::from), self.normal).abs()))
        {
            self.rejected = true;
            return;
        }
        let octant = 1u8 << ((y.atan2(x) * 4. / std::f64::consts::PI).floor() as i32).rem_euclid(8);
        let bin = |a: f64| ((a / self.radius + 1.) * 4.).clamp(0., 7.) as usize;
        let cell = 1u64 << (8 * bin(y) + bin(x));
        if h.abs() <= 0.06 && r <= self.radius {
            self.indices.push(i);
            self.top |= cell;
            if r >= 0.85 * self.radius {
                self.rim |= octant;
            }
        } else if h <= -0.22 {
            self.low = self.low.min(h);
            self.high = self.high.max(h);
            if r <= self.radius {
                self.backing |= cell;
            } else {
                self.surround |= octant;
            }
        } else {
            self.rejected = true;
        }
    }

    fn confirmed(&self) -> bool {
        // 8×8 footprint: require a filled core, a near-full circular rim,
        // and backing in every occupied cell AND all around the outside.
        const CORE: u64 = 0x3c7e_ffff_ffff_7e3c;
        !self.rejected
            && self.rim == 255
            && self.surround == 255
            && self.top & CORE == CORE
            && self.top & !self.backing == 0
            && self.high - self.low <= 0.10
    }
}

fn exclusions(cloud: &PointCloudBuffer) -> Vec<bool> {
    let mut discs: Vec<_> = cloud.markers.iter().filter_map(Disc::new).collect();
    if discs.is_empty() {
        return Vec::new();
    }
    // Index the small marker set, not the potentially multi-million-point scan.
    // A 4 mm box half-width includes the largest radius, guard and depth band.
    let cell = |p: Vec3| p.map(|x| (x / 8.).floor() as i32);
    let mut bins = HashMap::<_, Vec<usize>>::new();
    for (i, d) in discs.iter().enumerate() {
        let [a, b, c] = cell(d.center.map(|x| x - 4.));
        let [u, v, w] = cell(d.center.map(|x| x + 4.));
        for x in a..=u {
            for y in b..=v {
                for z in c..=w {
                    bins.entry([x, y, z]).or_default().push(i);
                }
            }
        }
    }
    for (i, p) in cloud.positions.iter().enumerate() {
        let p = p.map(f64::from);
        if let Some(ids) = bins.get(&cell(p)) {
            for &id in ids {
                discs[id].observe(i, p, cloud.normals.get(i).copied());
            }
        }
    }
    let mut omit = Vec::new();
    for d in discs.iter().filter(|d| d.confirmed()) {
        omit.resize(cloud.positions.len(), false);
        for &i in &d.indices {
            omit[i] = true;
        }
    }
    if omit.iter().all(|&b| b) {
        omit.clear();
    }
    omit
}

pub(super) fn write_cloud(
    writer: &mut BufWriter<File>,
    cloud: &PointCloudBuffer,
    format: ExportFormat,
) -> Result<(), String> {
    let omit = exclusions(cloud);
    let count = cloud.positions.len();
    let retained = count - omit.iter().filter(|&&b| b).count();
    let keep = |i: usize| omit.is_empty() || !omit[i];
    if format == ExportFormat::DxfCrossSection {
        let mut pts = Vec::with_capacity(retained);
        for (i, p) in cloud.positions.iter().enumerate() {
            if keep(i) {
                pts.push([p[0] as f64, p[2] as f64]);
            }
        }
        return write_dxf_cross_section(writer, &pts).map_err(|e| e.to_string());
    }
    // Borrow unfiltered arrays. Otherwise compact all channels together in
    // original order, reserving only the exact number of retained samples.
    let aligned = (cloud.normals.len() == count).then_some(cloud.normals.as_slice());
    let mut positions = (!omit.is_empty()).then(|| Vec::with_capacity(retained));
    let mut normals = (!omit.is_empty() && aligned.is_some()).then(|| Vec::with_capacity(retained));
    let mut colors = (cloud.colors_rgba.len() == count).then(|| Vec::with_capacity(retained));
    if positions.is_some() || colors.is_some() {
        for (i, &p) in cloud.positions.iter().enumerate() {
            if !keep(i) {
                continue;
            }
            if let Some(v) = &mut positions {
                v.push(p);
            }
            if let Some(v) = &mut normals {
                v.push(cloud.normals[i]);
            }
            if let Some(v) = &mut colors {
                let [r, g, b, _] = cloud.colors_rgba[i];
                v.push([r, g, b]);
            }
        }
    }
    write_ply_points(
        writer,
        positions.as_deref().unwrap_or(&cloud.positions),
        normals.as_deref().or(aligned),
        colors.as_deref(),
    )
    .map_err(|e| e.to_string())
}
