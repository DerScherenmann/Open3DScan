use super::*;
use io::Fallible;
// Class is defined by the visible evidence, not by an unseen continuation.
pub fn bores(dir: &Path, file: Option<&String>, negative: bool) -> Fallible<bool> {
    let mut labels = BTreeMap::new();
    if !negative {
        for line in fs::read_to_string(file.ok_or("need classes")?)?.lines() {
            let (k, v) = line.split_once(' ').ok_or("case class")?;
            if !matches!(v, "through" | "blind" | "unknown" | "pin" | "gap")
                || labels.insert(k.to_owned(), v.to_owned()).is_some()
            {
                return Err("invalid class".into());
            }
        }
    }
    let mut csv = String::from("case,expected,observed,status\n");
    let mut ok = true;
    let mut j = json!({"build":build_id()?,"seed":42,"generator":2,"mode":if negative{"false-through"}else{"bores"}});
    for (case, t) in [
        ("through", "through"),
        ("blind", "blind"),
        ("hidden", "unknown"),
        ("missing_back", "unknown"),
        ("pin", "pin"),
        ("round_gap", "gap"),
    ] {
        let observed = if negative {
            "through".into()
        } else {
            labels.remove(case).ok_or("incomplete cases")?
        };
        let s = series::specimen(case, 42);
        let has = |r| s.iter().any(|a| a.region == r);
        if has("exit") != (t == "through") || has("bottom") != (t == "blind") {
            return Err("evidence inconsistent".into());
        }
        j[case] = json!(hash(xyz(&control(&s, "raw"))));
        let pass = observed == t;
        ok &= pass;
        csv += &format!(
            "{case},{t},{observed},{}\n",
            if pass { "PASS" } else { "FAIL" }
        );
    }
    if !labels.is_empty() {
        return Err("extra cases".into());
    }
    j["status"] = json!(if ok { "PASS" } else { "FAIL" });
    fs::write(dir.join("metrics.csv"), csv)?;
    fs::write(dir.join("run.json"), j.to_string())?;
    Ok(ok)
}
pub fn release(dir: &Path) -> Fallible<bool> {
    let blocked = [
        "glm-detection",
        "glm-smoothing",
        "glm-reduction",
        "full-chain",
        "independent-CMM-and-repeats",
    ];
    fs::write(
        dir.join("run.json"),
        json!({"status":"BLOCKED","missing":blocked,"build":build_id()?}).to_string(),
    )?;
    Err("BLOCKED: no verified full-chain or CMM evidence".into())
}
