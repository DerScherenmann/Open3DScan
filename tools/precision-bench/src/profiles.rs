use super::*;
// Fixed stations in the known local frame, not aligned to measured points.
pub fn profiles(csv: &mut String, case: &str, seed: u64, s: &[Sample]) {
    let tilt: f64 = if case.starts_with("slant") { 0.35 } else { 0. };
    let (sn, cs) = tilt.sin_cos();
    let local = |[x, y, z]: P| [x * cs - z * sn, y, z * cs + x * sn];
    let count = if case == "density" { 16. } else { 48. };
    let mut stations: BTreeMap<i32, Vec<_>> = BTreeMap::new();
    for a in s
        .iter()
        .filter(|a| matches!(a.region, "wall" | "step" | "sink" | "pin"))
    {
        let t = local(a.truth);
        stations
            .entry((-3. * t[2]).round() as i32)
            .or_default()
            .push((t, local(a.raw)));
    }
    for (i, ring) in stations {
        let n = ring.len();
        let (truth, raw): (Vec<P>, Vec<P>) = ring.into_iter().unzip();
        let [x, y, r] = form::circle(&truth);
        let [u, v, q] = form::circle(&raw);
        let range = |points: &[P], a: f64, b: f64| {
            let rs = points.iter().map(|p| (p[0] - a).hypot(p[1] - b));
            rs.clone().fold(0., f64::max) - rs.fold(f64::INFINITY, f64::min)
        };
        *csv += &format!(
            "{case},{seed},{i},{:.9},{:.9},{:.9},{:.9},{:.9},{n},{:.9},{:.9},{:.9}\n",
            2. * r,
            2. * q,
            2. * (q - r),
            u - x,
            v - y,
            n as f64 / count,
            range(&truth, x, y),
            range(&raw, u, v)
        );
    }
}
