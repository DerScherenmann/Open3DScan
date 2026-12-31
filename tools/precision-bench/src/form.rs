use super::*;
// Regression against independent design stations, never a registration.
fn line(v: &[(f64, f64)]) -> (f64, f64) {
    let x = avg(v.iter().map(|p| p.0));
    let y = avg(v.iter().map(|p| p.1));
    let slope = v.iter().map(|&(a, b)| (a - x) * (b - y)).sum::<f64>()
        / v.iter().map(|p| (p.0 - x).powi(2)).sum::<f64>();
    (y - slope * x, slope)
}
fn norm(a: f64, b: f64) -> f64 {
    a.hypot(b).atan().to_degrees()
}
// Algebraic centre from centred second moments; mean geometric radius.
pub fn circle(v: &[P]) -> P {
    let x = avg(v.iter().map(|p| p[0]));
    let y = avg(v.iter().map(|p| p[1]));
    let (mut xx, mut xy, mut yy, mut a, mut b) = (0., 0., 0., 0., 0.);
    for p in v {
        let (u, w) = (p[0] - x, p[1] - y);
        xx += u * u;
        xy += u * w;
        yy += w * w;
        let q = (u * u + w * w) / 2.;
        a += u * q;
        b += w * q;
    }
    let det = xx * yy - xy * xy;
    if det < 1e-14 || v.len() < 4 {
        return [f64::NAN; 3];
    }
    let cx = x + (yy * a - xy * b) / det;
    let cy = y + (xx * b - xy * a) / det;
    [cx, cy, avg(v.iter().map(|p| (p[0] - cx).hypot(p[1] - cy)))]
}
pub fn extra(m: &mut Metrics, s: &[Sample], points: &[Option<P>]) {
    let select = |r: &'static str| {
        s.iter()
            .zip(points)
            .filter(move |(a, _)| a.region == r)
            .filter_map(|(a, p)| p.map(|v| (a.truth, v)))
    };
    let slope =
        |r, i: usize, j: usize| line(&select(r).map(|(a, v)| (a[i], v[j])).collect::<Vec<_>>()).1;
    let a = slope("plane", 0, 2);
    let b = slope("plane", 1, 2);
    let z = m["plane,position_mm"];
    m.insert("plane,tilt_deg".into(), norm(a, b));
    m.insert(
        "plane,scatter_mm".into(),
        avg(select("plane")
            .map(|(_, [x, y, h])| (h - z - a * (x - 4.875) - b * (y - 4.875)).powi(2)))
        .sqrt(),
    );
    let edge = select("edge").filter(|(p, _)| p[0] == 50.);
    m.insert(
        "edge,rounding_mm".into(),
        edge.clone().map(|(p, v)| dist(p, v)).fold(0., f64::max),
    );
    m.insert("edge,position_mm".into(), avg(edge.map(|(_, v)| v[0])));
    let flank = slope("flank", 2, 0).atan();
    let top = slope("edge", 0, 2).atan();
    m.insert("edge,angle_deg".into(), 90. - (flank + top).to_degrees());
    m.insert(
        "corner,angle_deg".into(),
        90. - (slope("end", 2, 1).atan() + slope("edge", 1, 2).atan()).to_degrees(),
    );
    m.insert(
        "corner,position_mm".into(),
        avg(select("end").map(|(_, v)| v[1])),
    );
    m.insert(
        "groove,width_mm".into(),
        avg(select("groove_right").map(|(_, v)| v[0]))
            - avg(select("groove_left").map(|(_, v)| v[0])),
    );
    for (r, x) in [("inner", 70.), ("outer", 75.)] {
        m.insert(
            format!("{r},radius_mm"),
            avg(select(r).map(|(_, p)| (p[0] - x).hypot(p[2]))),
        );
    }
    let mut slices = vec![];
    for i in 0..9 {
        let ring: Vec<_> = select("bore")
            .filter(|(a, _)| a[2] == -0.5 * i as f64)
            .map(|(_, p)| p)
            .collect();
        let [x, y, r] = circle(&ring);
        let h = avg(ring.iter().map(|p| p[2]));
        slices.push((h, x, y, r));
        m.insert(format!("section{i},diameter_mm"), 2. * r);
    }
    let (x, dx) = line(&slices.iter().map(|p| (p.0, p.1)).collect::<Vec<_>>());
    let (y, dy) = line(&slices.iter().map(|p| (p.0, p.2)).collect::<Vec<_>>());
    for (k, v) in [
        ("center_x_mm", x),
        ("center_y_mm", y),
        ("axis_deg", norm(dx, dy)),
        ("depth_mm", slices[0].0 - slices[8].0),
        ("diameter_mm", 2. * avg(slices.iter().map(|p| p.3))),
    ] {
        m.insert(format!("bore,{k}"), v);
    }
    // A 45-degree chamfer has x-z = constant; only actual interior supports it.
    let inside: Vec<_> = select("chamfer")
        .filter(|(_, p)| p[0] > 30.05 && p[2] < -0.05)
        .collect();
    let width = if inside.is_empty() {
        0.
    } else {
        avg(inside.iter().map(|(_, p)| p[0] - 30. - p[2]))
    };
    m.insert("chamfer,width_mm".into(), width);
}
