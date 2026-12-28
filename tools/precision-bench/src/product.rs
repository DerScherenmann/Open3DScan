use super::*;
use io::Fallible;
// Compile the exact unmodified Rust module, without invoking the C++ bridge.
#[cfg(feature = "product")]
#[allow(dead_code, clippy::all)]
mod imported {
    include!(concat!(env!("OUT_DIR"), "/entry.rs"));
}
#[cfg(feature = "product")]
use imported::gauss as g;
fn current() -> Fallible<String> {
    let stamp = identity::fingerprint()?;
    if stamp != env!("PRODUCT_SHA") {
        return Err("INVALID: source changed, rebuild".into());
    }
    Ok(stamp)
}
pub fn run(dir: &Path, s: &[Sample], mode: &str, args: &[String]) -> Fallible<bool> {
    let stamp = current()?;
    let start = std::time::Instant::now();
    let mut j = json!({"build":build_id()?,"sources":stamp,"editing_sha256":hash(fs::read("../../crates/scan-slam/src/editing.rs")?),"mode":mode,"generator":2,"seed":42,"frame":"ABC","unit":"mm","limits":serde_json::from_str::<Value>(LIMITS)?,"rollbacks":null});
    let ok = if mode == "voxel" {
        let size = args.get(3).map_or(Ok(0.2), |x| x.parse::<f64>())?;
        if !size.is_finite() || size <= 1e-6 {
            return Err("invalid voxel".into());
        }
        let input: Vec<_> = s.iter().map(|a| a.raw).collect();
        let now = std::time::Instant::now();
        let cloud = scan_slam::editing::voxel_downsample(&input, size);
        j["filter_us"] = json!(now.elapsed().as_micros());
        let (mapped, unknown) = io::associate(s, &cloud);
        let mut text = String::from("# mm ABC x y z\n");
        for [x, y, z] in &cloud {
            text += &format!("{x} {y} {z}\n");
        }
        fs::write(dir.join("voxel.xyz"), &text)?;
        j["actual_output_sha256"] = json!(hash(text));
        j["unassigned"] = json!(unknown);
        j["output_count"] = json!(cloud.len());
        j["requested_voxel_mm"] = json!(size);
        j["effective_voxel_mm"] = json!(size);
        let pass = compare(dir, s, mode, &mapped, 42)?;
        j["evaluation"] = serde_json::from_slice(&fs::read(dir.join("run.json"))?)?;
        pass && unknown == 0
    } else {
        #[cfg(not(feature = "product"))]
        return Err("BLOCKED: enable product".into());
        #[cfg(feature = "product")]
        {
            j["gauss_sha256"] = json!(hash(fs::read(identity::FIT)?));
            fits(dir, s, &mut j)?
        }
    };
    j["elapsed_us"] = json!(start.elapsed().as_micros());
    j["peak_kib"] = json!(peak());
    j["status"] = json!(if current().is_err() {
        "INVALID"
    } else if ok {
        "PASS"
    } else {
        "FAIL"
    });
    fs::write(dir.join("run.json"), serde_json::to_string_pretty(&j)?)?;
    current()?;
    Ok(ok)
}
#[cfg(feature = "product")]
fn cross(a: P, b: P) -> P {
    let n: P =
        std::array::from_fn(|i| a[(i + 1) % 3] * b[(i + 2) % 3] - b[(i + 1) % 3] * a[(i + 2) % 3]);
    n.map(|v| v / dot(n, n).sqrt())
}
// Finite differences on acquisition grid; no analytic normals, axis or radii supplied.
#[cfg(feature = "product")]
fn normals(p: &[P], rows: usize) -> Vec<P> {
    (0..p.len())
        .map(|i| {
            let row = i % rows;
            let u = add(
                p[if i + rows < p.len() { i + rows } else { i }],
                p[if i >= rows { i - rows } else { i }],
                -1.,
            );
            let w = add(
                p[if row + 1 < rows { i + 1 } else { i }],
                p[if row > 0 { i - 1 } else { i }],
                -1.,
            );
            cross(w, u)
        })
        .collect()
}
#[cfg(feature = "product")]
fn fits(dir: &Path, s: &[Sample], j: &mut Value) -> Fallible<bool> {
    let limits: Value = serde_json::from_str(LIMITS)?;
    let mut csv = String::from("case,method,metric,truth,measured,residual,limit,status\n");
    let mut md = String::from(
        "# Gauß · synthetische Eingabe, feste manuelle Auswahl\n\nFall|Fit|Messgröße|Ist|Fit−Ist|Grenze|Status\n---|---|---|---:|---:|---:|---\n",
    );
    let mut ok = true;
    let mut record = |case: &str, mode: &str, key: &str, t: f64, v: f64, l: f64| {
        let pass = (v - t).abs() <= l;
        ok &= pass;
        let status = if pass { "PASS" } else { "FAIL" };
        csv += &format!("{case},{mode},{key},{t},{v},{},{l},{status}\n", v - t);
        md += &format!("{case}|{mode}|{key}|{t:.6}|{:.6}|{l}|{status}\n", v - t);
    };
    let plane: Vec<_> = s
        .iter()
        .filter(|a| a.region == "plane")
        .map(|a| a.raw)
        .collect();
    let idx: Vec<_> = (0..plane.len() as u32).collect();
    let (pl, stats) = g::fit_plane(&plane, &idx).map_err(|e| e.reason())?;
    record(
        "plane",
        "free",
        "position_mm",
        0.,
        pl.point[2],
        limits["position_mm"].as_f64().unwrap(),
    );
    record(
        "plane",
        "free",
        "angle_deg",
        0.,
        pl.normal[2].abs().min(1.).acos().to_degrees(),
        limits["angle_deg"].as_f64().unwrap(),
    );
    j["plane"] = json!({"input_sha256":hash(xyz(&plane.iter().copied().map(Some).collect::<Vec<_>>()) ),"fit_rms_mm":stats.rms_mm});
    for case in [
        "base",
        "shift",
        "diameter",
        "slant",
        "partial",
        "density",
        "step",
        "sink",
        "outlier",
        "step-mixed",
        "sink-mixed",
    ] {
        let mixed = case.ends_with("-mixed");
        let samples = series::specimen(case.trim_end_matches("-mixed"), 42);
        let wall: Vec<_> = samples
            .iter()
            .filter(|a| a.region == "wall" || (mixed && matches!(a.region, "step" | "sink")))
            .collect();
        let rows = if matches!(case, "step" | "sink") {
            10
        } else {
            13
        };
        let p: Vec<_> = wall.iter().map(|a| a.raw).collect();
        let n = normals(&p, rows);
        let idx: Vec<_> = (0..p.len() as u32).collect();
        let text = xyz(&p.iter().copied().map(Some).collect::<Vec<_>>());
        fs::write(dir.join(format!("{case}.xyz")), &text)?;
        j[case] = json!({"input_sha256":hash(text),"count":p.len(),"rows":rows});
        let angle: f64 = if case == "slant" { 0.35 } else { 0. };
        let axis = [angle.sin(), 0., angle.cos()];
        let x = if case == "shift" { 0.025 } else { 0. };
        let d = if case == "diameter" { 10.025 } else { 10. };
        if case == "diameter" {
            let xy: Vec<_> = p.iter().step_by(rows).map(|p| [p[0], p[1]]).collect();
            match g::fit_circle_2d(&xy) {
                Ok(c) => {
                    record(
                        case,
                        "circle",
                        "diameter_mm",
                        d,
                        2. * c.radius_mm,
                        limits["diameter_mm"].as_f64().unwrap(),
                    );
                    record(
                        case,
                        "circle",
                        "center_mm",
                        0.,
                        c.center[0].hypot(c.center[1]),
                        limits["position_mm"].as_f64().unwrap(),
                    );
                }
                Err(e) => {
                    j[case]["circle"] = json!(e.reason());
                    record(case, "circle", "available", 1., 0., 0.);
                }
            }
        }
        for mode in ["free", "held", "sigma", "seeded", "window"] {
            if mixed && mode != "window" {
                continue;
            }
            if (mode == "seeded" && case != "base")
                || (mode == "window" && !mixed && !matches!(case, "step" | "sink"))
            {
                continue;
            }
            if mode == "held" && case != "diameter" || mode == "sigma" && case != "outlier" {
                continue;
            }
            let opts = g::MeasureOptions {
                sigma_factor: if mode == "sigma" { 3. } else { 0. },
                held_radius_mm: (mode == "held").then_some(5.),
                window_inset_mm: (mode == "window").then_some(if mixed {
                    [1., 1.]
                } else {
                    [0.5, 0.5]
                }),
                min_support: 30,
            };
            let now = std::time::Instant::now();
            let fit = if mode == "seeded" {
                g::measure_cylinder_from_seed(&p, &n, 6, &opts)
            } else {
                g::measure_cylinder_on_indices(&p, &n, &idx, &opts)
            };
            let us = now.elapsed().as_micros();
            let f = match fit {
                Ok(f) => f,
                Err(e) => {
                    j[case][mode] = json!({"error":e.reason(),"us":us});
                    record(case, mode, "available", 1., 0., 0.);
                    continue;
                }
            };
            let original = f;
            let proposal = if j["mode"] == "fits-precision" {
                Some(
                    g::precision_cylinder(&p, &n, &original.region, &opts)
                        .map_err(|e| e.reason())?,
                )
            } else {
                None
            };
            let f = proposal.as_ref().map_or(&original, |v| &v.support);
            let c = proposal.as_ref().map_or(f.cylinder, |v| v.cylinder);
            let center = add(c.point, c.axis, -c.point[2] / c.axis[2]);
            let err = dot(c.axis, axis).abs().clamp(0., 1.).acos().to_degrees();
            let dia = 2. * c.radius_mm;
            j[case][mode] = json!({"window_requested_mm":opts.window_inset_mm,"window_applied":f.window_applied,"sigma_factor":opts.sigma_factor,"held_radius_mm":opts.held_radius_mm,"min_support":30,"used":f.used.len(),"non_wall_used":f.used.iter().filter(|&&i|wall[i as usize].region!="wall").count(),"excluded":f.excluded,"rms_mm":f.stats.rms_mm,"coverage_deg":f.coverage_deg,"length_mm":f.length_mm,"support_mm":f.support_mm,"us":us,"converged":f.refine_converged});
            let mut method = mode.to_owned();
            if let Some(v) = &proposal {
                let entry = &mut j[case][mode];
                entry["original_diameter_mm"] = json!(2. * original.cylinder.radius_mm);
                entry["original_axis"] = json!(original.cylinder.axis);
                entry["original_used"] = json!(original.used.len());
                entry["ist_method"] = json!(if v.axis_support.is_some() {
                    "wall_axis"
                } else if v.robust {
                    "robust"
                } else if original.held_radius_mm.is_some() {
                    "free"
                } else {
                    "original"
                });
                entry["axis_used"] = json!(v.axis_support.as_ref().map_or(f.used.len(), Vec::len));
                entry["rms_mm"] = json!(v.rms_mm);
                entry["effective_sigma"] = json!(if v.robust { 3. } else { opts.sigma_factor });
                entry["us"] = json!(now.elapsed().as_micros());
                if entry["ist_method"] != "original" {
                    method = format!("{mode}->{}", entry["ist_method"].as_str().unwrap());
                }
            }
            let mode = method.as_str();
            if mixed {
                record(
                    case,
                    mode,
                    "non_wall_used",
                    0.,
                    f.used
                        .iter()
                        .filter(|&&i| wall[i as usize].region != "wall")
                        .count() as f64,
                    0.,
                );
            }
            if mode == "window" {
                record(
                    case,
                    mode,
                    "window_applied",
                    1.,
                    u8::from(f.window_applied) as f64,
                    0.,
                );
            }
            for (key, t, v, l) in [
                ("diameter_mm", d, dia, "diameter_mm"),
                ("axis_deg", 0., err, "angle_deg"),
                ("center_x_mm", x, center[0], "position_mm"),
                ("center_y_mm", 0., center[1], "position_mm"),
            ] {
                record(case, mode, key, t, v, limits[l].as_f64().unwrap());
            }
            record(
                case,
                mode,
                "converged",
                1.,
                u8::from(f.refine_converged) as f64,
                0.,
            );
        }
    }
    fs::write(dir.join("metrics.csv"), csv)?;
    fs::write(dir.join("report.md"), md)?;
    Ok(ok)
}
