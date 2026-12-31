use serde_json::{Value, json};
use std::{collections::BTreeMap, fs, path::Path};
type P = [f64; 3];
type Metrics = BTreeMap<String, f64>;
const LIMITS: &str = include_str!("../limits-v1.json");
fn avg(i: impl Iterator<Item = f64>) -> f64 {
    let (s, n) = i.fold((0., 0usize), |(s, n), v| (s + v, n + 1));
    s / n as f64
}
#[cfg(feature = "voxel")]
mod identity;
#[cfg(feature = "voxel")]
mod product;
fn peak() -> Option<u64> {
    fs::read_to_string("/proc/self/status")
        .ok()?
        .lines()
        .find(|l| l.starts_with("VmHWM:"))?
        .split_whitespace()
        .nth(1)?
        .parse()
        .ok()
}
mod evidence;
mod fixture;
mod form;
mod io;
mod metrics;
mod profiles;
mod receipt;
mod series;
use fixture::*;
use metrics::measure;
use sha2::{Digest, Sha256};
fn hash(data: impl AsRef<[u8]>) -> String {
    format!("{:x}", Sha256::digest(data))
}
fn build_id() -> std::io::Result<String> {
    Ok(hash(fs::read(std::env::current_exe()?)?))
}
fn compare(
    dir: &Path,
    s: &[Sample],
    mode: &str,
    out: &[Option<P>],
    seed: u64,
) -> Result<bool, Box<dyn std::error::Error>> {
    let start = std::time::Instant::now();
    let limits: Value = serde_json::from_str(LIMITS)?;
    let cad = measure(s, &s.iter().map(|a| Some(a.cad)).collect::<Vec<_>>());
    let truth = measure(s, &control(s, "quick"));
    let input = control(s, "raw");
    let raw = measure(s, &input);
    let result = measure(s, out);
    let mut csv = String::from(
        "region,metric,cad,truth,candidate,manufacture,raw_error,residual,effect,limit,status\n",
    );
    let mut md = format!(
        "# {mode} · synthetisch · ABC · mm/Grad\n\nMerkmal|Roh−Ist|Ausgabe−Ist|Δ|Grenze|Status\n---|---:|---:|---:|---:|---\n"
    );
    let mut ok = true;
    for (k, &t) in &truth {
        let c = cad[k];
        let r = raw[k];
        let v = result[k];
        let name = k.split(',').next_back().unwrap();
        let limit = match name {
            "coverage" => limits["coverage"].as_f64(),
            "valid" | "missing" | "p95_mm" => None,
            "displacement_mm" => limits["max_mm"].as_f64(),
            "mixed" => Some(0.),
            "axis_deg" | "tilt_deg" => limits["angle_deg"].as_f64(),
            "scatter_mm" => limits["rms_mm"].as_f64(),
            "radius_mm" | "rounding_mm" | "center_x_mm" | "center_y_mm" | "mean_mm" => {
                limits["position_mm"].as_f64()
            }
            "rms_mm" if k == "plane,rms_mm" => Some(r * limits["plane_ratio"].as_f64().unwrap()),
            _ => limits[name].as_f64(),
        };
        let pass = v.is_finite()
            && limit.is_none_or(|l| {
                if name == "coverage" {
                    v >= l
                } else {
                    (v - t).abs() <= l
                }
            });
        ok &= pass;
        let status = if !pass {
            "FAIL"
        } else if limit.is_some() {
            "PASS"
        } else {
            "INFO"
        };
        let bound = limit.map_or("-".into(), |l| format!("{l:.9}"));
        csv += &format!(
            "{k},{c:.9},{t:.9},{v:.9},{:.9},{:.9},{:.9},{:.9},{bound},{status}\n",
            t - c,
            r - t,
            v - t,
            v - r
        );
        if limit.is_some() {
            md += &format!(
                "{k}|{:.6}|{:.6}|{:.6}|{bound}|{status}\n",
                r - t,
                v - t,
                v - r
            );
        }
    }
    let input = xyz(&input);
    let output = xyz(out);
    fs::write(dir.join("input.xyz"), &input)?;
    fs::write(dir.join("output.xyz"), &output)?;
    fs::write(dir.join("metrics.csv"), csv)?;
    fs::write(dir.join("report.md"), md)?;
    let j = json!({"status":if ok{"PASS"}else{"FAIL"},"mode":mode,"case":"scene-v2","generator":2,"seed":seed,"unit":"mm","frame":"ABC","limits":limits,"input_sha256":hash(input),"output_sha256":hash(output),"build_sha256":hash(fs::read(std::env::current_exe()?)?),"points":s.len(),"remaining":out.iter().flatten().count(),"peak_kib":peak(),"evaluation_us":start.elapsed().as_micros()});
    fs::write(dir.join("run.json"), serde_json::to_string_pretty(&j)?)?;
    Ok(ok)
}
fn execute() -> Result<bool, Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().collect();
    if args.len() < 3 {
        return Err("MODE NEW_DIR".into());
    }
    let mode = args[1].as_str();
    let dir = Path::new(&args[2]);
    fs::create_dir(dir)?;
    if mode == "release" {
        return evidence::release(dir);
    }
    if matches!(mode, "false-through" | "bores") {
        return evidence::bores(dir, args.get(3), mode == "false-through");
    }
    if mode == "step" {
        return io::step(dir, &args);
    }
    let s = scene(42);
    #[cfg(feature = "voxel")]
    if matches!(mode, "voxel" | "fits" | "fits-precision") {
        return product::run(dir, &s, mode, &args);
    }
    if mode == "receipt" {
        return receipt::evaluate(dir, &s, args.get(3).ok_or("receipt.json")?);
    }
    if mode == "score" {
        let text = fs::read_to_string(args.get(3).ok_or("file")?)?;
        return compare(dir, &s, mode, &io::parse(&s, &text)?, 42);
    }
    if mode == "detect" || mode == "confused" {
        let mut labels = vec![String::from("unknown"); s.len()];
        if mode == "detect" {
            let mut seen = std::collections::BTreeSet::new();
            for row in fs::read_to_string(args.get(3).ok_or("file")?)?.lines() {
                let (i, r) = row.split_once(' ').ok_or("id class")?;
                let i: usize = i.parse()?;
                if !seen.insert(i)
                    || i >= s.len()
                    || !r.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
                {
                    return Err("invalid label".into());
                }
                labels[i] = r.to_owned();
            }
        }
        return io::detect(dir, &s, &labels);
    }
    if mode == "series" {
        return series::run(dir);
    }
    if !matches!(
        mode,
        "slide"
            | "transform"
            | "inverse"
            | "detail"
            | "quick"
            | "raw"
            | "offset"
            | "cad"
            | "erase"
            | "mix"
            | "drop"
            | "trim"
            | "unlock"
    ) {
        return Err("BLOCKED: missing procedure or mandatory cases".into());
    }
    compare(dir, &s, mode, &control(&s, mode), 42)
}
fn main() {
    std::process::exit(match execute() {
        Ok(true) => 0,
        Ok(false) => 1,
        Err(e) => {
            eprintln!("{e}");
            2
        }
    })
}
