use super::*;
fn rms(v: &[f64]) -> f64 {
    avg(v.iter().map(|d| d * d)).sqrt()
}
pub fn measure(s: &[Sample], points: &[Option<P>]) -> Metrics {
    let mut groups: BTreeMap<_, Vec<_>> = BTreeMap::new();
    let mut m = Metrics::new();
    for (a, p) in s.iter().zip(points) {
        groups.entry(a.region).or_default().push((a, *p));
    }
    let mut all = vec![];
    for (&r, g) in &groups {
        let errors: Vec<_> = g
            .iter()
            .filter_map(|(a, p)| p.map(|v| dot(add(v, a.truth, -1.), a.normal)))
            .collect();
        all.extend_from_slice(&errors);
        let displacement = g
            .iter()
            .filter_map(|(a, p)| p.map(|v| dist(a.truth, v)))
            .fold(0., f64::max);
        m.insert(format!("{r},displacement_mm"), displacement);
        let mut abs: Vec<_> = errors.iter().map(|d| d.abs()).collect();
        abs.sort_by(f64::total_cmp);
        let n = errors.len();
        for (name, value) in [
            ("coverage", n as f64 / g.len() as f64),
            ("valid", n as f64),
            ("missing", (g.len() - n) as f64),
            ("mean_mm", avg(errors.iter().copied())),
            ("rms_mm", rms(&errors)),
            (
                "p95_mm",
                abs.get((n * 95).div_ceil(100).saturating_sub(1))
                    .copied()
                    .unwrap_or(f64::NAN),
            ),
            ("max_mm", abs.last().copied().unwrap_or(f64::NAN)),
        ] {
            m.insert(format!("{r},{name}"), value);
        }
    }
    m.insert("global,rms_mm".into(), rms(&all));
    let pts = |r: &str| groups[r].iter().filter_map(|(_, p)| *p);
    m.insert("plane,position_mm".into(), avg(pts("plane").map(|p| p[2])));

    m.insert(
        "wall,width_mm".into(),
        avg(pts("front").map(|p| p[2])) - avg(pts("back").map(|p| p[2])),
    );
    m.insert(
        "wall,mixed".into(),
        pts("front").filter(|p| p[2] <= 0.04).count() as f64,
    );
    m.insert(
        "protected,lock_mm".into(),
        s.iter()
            .zip(points)
            .filter(|(a, _)| a.locked)
            .map(|(a, p)| p.map_or(f64::INFINITY, |v| dist(v, a.raw)))
            .fold(0., f64::max),
    );
    form::extra(&mut m, s, points);
    m
}
