use super::*;
use profiles::profiles;
use std::f64::consts::TAU;
pub const CASES: &str = "base shift diameter oval taper wave density oblique gap outlier stripe slant partial step sink blind through pin round_gap hidden missing_back tiny resolved corner groove inner outer slant+oval gap+stripe";
pub fn specimen(case: &str, mut seed: u64) -> Vec<Sample> {
    let has = |k| case.split('+').any(|s| s == k);
    if matches!(case, "corner" | "groove" | "inner" | "outer" | "resolved") {
        return scene(seed)
            .into_iter()
            .filter(|a| match case {
                "corner" => matches!(a.region, "edge" | "flank" | "end"),
                "groove" => a.region.starts_with("groove") || a.region == "floor",
                "resolved" => matches!(a.region, "chamfer" | "top" | "side"),
                _ => a.region == case,
            })
            .collect();
    }
    let mut v = vec![];
    let angle: f64 = if has("slant") { 0.35 } else { 0. };
    let (sn, cs) = angle.sin_cos();
    let rotate = |[x, y, z]: P| [x * cs + z * sn, y, z * cs - x * sn];
    let mut put = |region, cad, truth, normal, band: usize| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        let mut err = ((seed >> 32) as f64 / u32::MAX as f64 - 0.5) * 0.04;
        if has("stripe") && band == 3 {
            err += 0.04
        }
        if has("outlier") && v.len() % 37 == 0 {
            err += 0.3
        }
        let mut raw = add(truth, normal, err);
        if has("oblique") {
            raw[0] += err * 2.;
        }
        v.push(Sample {
            region,
            cad: rotate(cad),
            truth: rotate(truth),
            normal: rotate(normal),
            raw: rotate(raw),
            locked: false,
        });
    };
    if has("tiny") {
        for i in 0..8 {
            let y = i as f64 * 0.1;
            for (r, p, n) in [("top", [0.1, y, 0.], Z), ("side", [0., y, -0.1], X)] {
                put(r, p, p, n, i)
            }
        }
        return v;
    }
    let count = if has("density") { 16 } else { 48 };
    for i in 0..count {
        let t = TAU * i as f64 / count as f64;
        let (y, x) = t.sin_cos();
        let n = [x, y, 0.];
        let shift = if has("shift") { 0.025 } else { 0. };
        for j in 0..=12 {
            let h = j as f64 / 3.;
            if has("round_gap")
                || (has("partial") && i >= count / 3)
                || (has("gap") && i < 8 && (3..8).contains(&j))
            {
                continue;
            }
            let mut r = 5.;
            if has("diameter") {
                r += 0.0125
            }
            if has("oval") {
                r += 0.02 * (2. * t).cos()
            }
            if has("taper") {
                r += 0.01 * h
            }
            if has("wave") {
                r += 0.008 * (6. * t).cos()
            }
            let (class, extra) = if has("step") && j < 3 {
                ("step", 1.)
            } else if has("sink") && j < 3 {
                ("sink", 1. - h)
            } else if has("pin") {
                ("pin", 0.)
            } else {
                ("wall", 0.)
            };
            let z = if has("pin") { h } else { -h };
            let cad = add([0., 0., z], n, 5. + extra);
            let truth = add([shift, 0., z], n, r + extra);
            let normal = if class == "sink" {
                add(n, Z, -1.).map(|u| u / std::f64::consts::SQRT_2)
            } else {
                n
            };
            put(class, cad, truth, normal, j);
        }
        for j in 1..=4 {
            let r = if has("step") || has("sink") { 6. } else { 5. };
            let top = add([0.; 3], n, r + j as f64 * 0.25);
            put("rim", top, top, Z, j);
            if has("through") {
                let p = add(top, Z, -4.);
                put("exit", p, p, [0., 0., -1.], j)
            }
            if has("blind") {
                let p = add([0., 0., -4.], n, j as f64);
                put("bottom", p, p, Z, j)
            }
            if has("hidden") {
                let p = add(top, Z, -6.);
                put("rear", p, p, [0., 0., -1.], j)
            }
        }
    }
    v
}
pub fn run(dir: &Path) -> Result<bool, Box<dyn std::error::Error>> {
    let mut csv = String::from(
        "case,seed,region,n,mean_mm,rms_mm,p95_mm,max_mm,truth_minus_cad_mm,input_sha256,status\n",
    );
    let mut sections = String::from(
        "case,seed,station,truth_diameter_mm,raw_diameter_mm,error_mm,center_x_error_mm,center_y_error_mm,samples,angular_fraction,radial_range_truth_mm,radial_range_raw_mm\n",
    );
    let mut count = 0;
    for case in CASES.split_whitespace() {
        for seed in [42, 73, 109] {
            let s = specimen(case, seed);
            profiles(&mut sections, case, seed, &s);
            let text = xyz(&control(&s, "raw"));
            let id = hash(&text);
            fs::write(dir.join(format!("{case}-{seed}.xyz")), text)?;
            let mut groups: BTreeMap<_, Vec<_>> = BTreeMap::new();
            for a in &s {
                groups.entry(a.region).or_default().push(a);
            }
            for (r, g) in groups {
                let err: Vec<_> = g
                    .iter()
                    .map(|a| dot(add(a.raw, a.truth, -1.), a.normal))
                    .collect();
                let n = err.len();
                let bias = avg(err.iter().copied());
                let rms = avg(err.iter().map(|d| d * d)).sqrt();
                let mut abs: Vec<_> = err.iter().map(|d| d.abs()).collect();
                abs.sort_by(f64::total_cmp);
                let manufacture = avg(g.iter().map(|a| dot(add(a.truth, a.cad, -1.), a.normal)));
                let status = if case == "tiny" { "UNRESOLVED" } else { "RAW" };
                csv += &format!(
                    "{case},{seed},{r},{n},{bias},{rms},{},{},{manufacture},{id},{status}\n",
                    abs[(95 * n).div_ceil(100) - 1],
                    abs[n - 1]
                );
            }
            count += 1;
        }
    }
    fs::write(dir.join("sections.csv"), sections)?;
    fs::write(dir.join("series.csv"), csv)?;
    fs::write(dir.join("run.json"),json!({"generator":2,"cases":CASES,"runs":count,"seeds":[42,73,109],"unit":"mm","frame":"ABC","mode":"synthetic input characterization","build":build_id()?}).to_string())?;
    Ok(true)
}
