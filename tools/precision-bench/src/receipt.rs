use super::*;
use io::Fallible;
#[derive(serde::Deserialize)]
struct Receipt {
    case: String,
    unit: String,
    frame: String,
    seed: u64,
    stage: String,
    method: String,
    revision: String,
    input_sha256: String,
    output_sha256: String,
    requested: Value,
    effective: Value,
    rollbacks: u64,
    runtime_us: u64,
}
pub fn evaluate(dir: &Path, s: &[Sample], file: &str) -> Fallible<bool> {
    let path = Path::new(file);
    let bytes = fs::read(path)?;
    let r: Receipt = serde_json::from_slice(&bytes)?;
    let text = fs::read_to_string(path.with_file_name("output.xyz"))?;
    if r.case != "scene-v2"
        || r.unit != "mm"
        || r.frame != "ABC"
        || r.seed != 42
        || !matches!(r.stage.as_str(), "smooth" | "reduce" | "chain")
        || r.method.trim().is_empty()
        || r.revision.trim().is_empty()
        || !r.requested.is_object()
        || !r.effective.is_object()
        || r.input_sha256 != hash(xyz(&control(s, "raw")))
        || r.output_sha256 != hash(&text)
    {
        return Err("invalid receipt / input binding".into());
    }
    fs::write(dir.join("receipt.json"), bytes)?;
    fs::write(dir.join("original.xyz"), &text)?;
    let result = compare(dir, s, &r.stage, &io::parse(s, &text)?, 42)?;
    let mut j: Value = serde_json::from_slice(&fs::read(dir.join("run.json"))?)?;
    j["runtime_us"] = json!(r.runtime_us);
    j["rollbacks"] = json!(r.rollbacks);
    j["method"] = json!(r.method);
    j["revision"] = json!(r.revision);
    fs::write(dir.join("run.json"), serde_json::to_string_pretty(&j)?)?;
    Ok(result)
}
