use super::*;
pub type Fallible<T> = Result<T, Box<dyn std::error::Error>>;
// One nearest cell, strict spatial gate. Ambiguous ties remain unsupported.
pub fn associate(s: &[Sample], points: &[P]) -> (Vec<Option<P>>, usize) {
    let gate = serde_json::from_str::<Value>(LIMITS).unwrap()["association_mm"]
        .as_f64()
        .unwrap();
    let mut out = vec![None; s.len()];
    let mut unmatched = 0;
    for &p in points {
        let (mut best, mut idx) = (gate, None);
        for (i, a) in s.iter().enumerate() {
            let d = dist(a.truth, p);
            if (best - d).abs() < 1e-10 {
                idx = None
            } else if d < best {
                best = d;
                idx = Some(i)
            }
        }
        if let Some(i) = idx
            && out[i].is_none()
        {
            out[i] = Some(p);
            continue;
        }
        unmatched += 1;
    }
    (out, unmatched)
}
pub fn parse(s: &[Sample], text: &str) -> Fallible<Vec<Option<P>>> {
    let mut rows = text.lines();
    let ids = match rows.next() {
        Some("# mm ABC x y z id") => true,
        Some("# mm ABC x y z") => false,
        _ => return Err("missing header / unit / frame".into()),
    };
    let mut out = vec![None; s.len()];
    let mut cloud = vec![];
    for row in rows {
        let mut fields = row.split_whitespace();
        let mut p = [0_f64; 3];
        for x in &mut p {
            *x = fields.next().ok_or("short row")?.parse()?;
            if !x.is_finite() {
                return Err("nonfinite".into());
            }
        }
        if ids {
            let i: usize = fields.next().ok_or("missing id")?.parse()?;
            if i >= s.len() || out[i].is_some() {
                return Err("invalid id".into());
            }
            out[i] = Some(p);
        }
        if fields.next().is_some() {
            return Err("trailing fields".into());
        }
        cloud.push(p);
    }
    if cloud.is_empty() {
        return Err("empty".into());
    }
    if !ids {
        let (mapped, unknown) = associate(s, &cloud);
        if unknown > 0 {
            return Err("unassigned or duplicate cells".into());
        }
        out = mapped;
    }
    Ok(out)
}
pub fn detect(dir: &Path, s: &[Sample], labels: &[String]) -> Fallible<bool> {
    if labels.len() != s.len() {
        return Err("label count".into());
    }
    let mut csv = String::from("region,metric,value,limit,status\n");
    let mut matrix = BTreeMap::new();
    let mut ok = true;
    let limits: Value = serde_json::from_str(LIMITS)?;
    for (a, b) in s.iter().zip(labels) {
        *matrix.entry((a.region, b)).or_insert(0usize) += 1;
    }
    for r in s
        .iter()
        .map(|a| a.region)
        .collect::<std::collections::BTreeSet<_>>()
    {
        let n = s.iter().filter(|a| a.region == r).count();
        let predicted = labels.iter().filter(|b| *b == r).count();
        let tp = s
            .iter()
            .zip(labels)
            .filter(|(a, b)| a.region == r && *b == r)
            .count();
        let uncertain = s
            .iter()
            .zip(labels)
            .filter(|(a, b)| a.region == r && *b == "unknown")
            .count();
        for (k, d) in [
            ("precision", tp as f64 / predicted.max(1) as f64),
            ("recall", tp as f64 / n as f64),
            ("uncertain", uncertain as f64 / n as f64),
        ] {
            let l = limits[k].as_f64().unwrap_or(0.);
            let pass = if k == "uncertain" { d == 0. } else { d >= l };
            ok &= pass;
            csv += &format!("{r},{k},{d},{l},{}\n", if pass { "PASS" } else { "FAIL" });
        }
    }
    let mut confusion = String::from("truth,predicted,n\n");
    for ((r, b), n) in matrix {
        confusion += &format!("{r},{b},{n}\n");
    }
    fs::write(dir.join("confusion.csv"), confusion)?;
    fs::write(dir.join("metrics.csv"), csv)?;
    fs::write(dir.join("run.json"),json!({"build":build_id()?,"labels":hash(labels.join("\n")),"status":if ok{"PASS"}else{"FAIL"}}).to_string())?;
    Ok(ok)
}
// Narrow Part 21 diagnostic, not a B-rep reader. Ignore auxiliary construction points.
fn vertices(file: &str) -> Fallible<(P, Value)> {
    let bytes = fs::read(file)?;
    let text = String::from_utf8_lossy(&bytes)
        .split_whitespace()
        .collect::<String>();
    if !text.contains("SI_UNIT(.MILLI.,.METRE.)") {
        return Err("mm not established".into());
    }
    let mut positions = BTreeMap::new();
    let mut ids = vec![];
    for row in text.split(';') {
        let Some((id, data)) = row.split_once('=') else {
            continue;
        };
        if data.starts_with("CARTESIAN_POINT(") {
            let coords = data
                .rsplit_once('(')
                .ok_or("point syntax")?
                .1
                .trim_end_matches(')')
                .split(',')
                .map(str::parse::<f64>)
                .collect::<Result<Vec<_>, _>>()?;
            if coords.len() == 3 {
                positions.insert(id, coords);
            }
        } else if data.starts_with("VERTEX_POINT(") {
            ids.push(
                data.rsplit_once(',')
                    .ok_or("vertex syntax")?
                    .1
                    .trim_end_matches(')'),
            );
        }
    }
    if ids.len() < 2 {
        return Err("no vertices".into());
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for id in &ids {
        let p = positions.get(id).ok_or("unresolved vertex")?;
        for i in 0..3 {
            if !p[i].is_finite() {
                return Err("invalid vertex".into());
            }
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    let span = add(hi, lo, -1.);
    Ok((
        span,
        json!({"sha256":hash(bytes),"vertices":ids.len(),"min":lo,"max":hi,"span_mm":span}),
    ))
}
pub fn step(dir: &Path, args: &[String]) -> Fallible<bool> {
    if args.len() != 5 {
        return Err("step OUT IDEAL ACTUAL".into());
    }
    let (a, ideal) = vertices(&args[3])?;
    let (b, actual) = vertices(&args[4])?;
    fs::write(
        dir.join("run.json"),
        serde_json::to_string_pretty(
            &json!({"build":build_id()?,"ideal":ideal,"actual":actual,"longest_span_difference_mm":b.into_iter().fold(0.,f64::max)-a.into_iter().fold(0.,f64::max),"registration":"not established; no componentwise comparison","status":"DESCRIPTIVE_ONLY"}),
        )?,
    )?;
    Ok(true)
}
