//! Hardware-free argument validation for capture integrity checks.
use std::path::PathBuf;

#[derive(Debug, PartialEq, Eq)]
pub struct Options {
    pub raw: PathBuf,
    pub derived: Option<PathBuf>,
}

pub fn parse(args: &[String]) -> Result<Options, String> {
    let usage = "Usage: scan-cli verify-capture <RECORDING.raptor-raw> [--derived FILE.raptor-derv]";
    let Some(raw) = args.first().filter(|v| !v.starts_with('-')) else {
        return Err(usage.into());
    };
    let derived = match &args[1..] {
        [] => None,
        [flag, path] if flag == "--derived" && !path.starts_with('-') => Some(PathBuf::from(path)),
        _ => return Err(usage.into()),
    };
    Ok(Options { raw: PathBuf::from(raw), derived })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(values: &[&str]) -> Vec<String> { values.iter().map(|s| s.to_string()).collect() }

    #[test]
    fn preserves_literal_recording_and_derived_paths() {
        let options = parse(&args(&["folder/scan name.raptor-raw", "--derived", "folder/same.raptor-derv"])).unwrap();
        assert_eq!(options.raw, PathBuf::from("folder/scan name.raptor-raw"));
        assert_eq!(options.derived, Some(PathBuf::from("folder/same.raptor-derv")));
    }

    #[test]
    fn requires_explicit_well_formed_arguments_without_guessing_paths() {
        assert!(parse(&[]).is_err());
        assert!(parse(&args(&["a", "--derived"])).is_err());
        assert!(parse(&args(&["a", "--unknown", "b"])).is_err());
        assert!(parse(&args(&["a", "--derived", "b", "extra"])).is_err());
        assert!(parse(&args(&["a"])).unwrap().derived.is_none());
    }
}
