//! Capture-first release entrypoint policy: demo data is always opt-in.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BackendMode {
    Live,
    Mock,
}

pub fn select_backend(mock: bool, live: bool, smoke: bool) -> Result<BackendMode, &'static str> {
    if mock && live {
        return Err("--mock and --live are mutually exclusive");
    }
    Ok(if mock || (smoke && !live) {
        BackendMode::Mock
    } else {
        BackendMode::Live
    })
}

pub const APP_VERSION: &str = concat!(
    env!("CARGO_PKG_VERSION_MAJOR"),
    ".",
    env!("CARGO_PKG_VERSION_MINOR"),
    " · Build ",
    env!("ODS_BUILD_NUMBER")
);
pub const REVISION: &str = env!("ODS_REVISION");

pub fn version() -> String {
    format!(
        "Open3DScan Capture RC1 | {APP_VERSION} | {} | revision {} | stable-uniform-cpu | {}",
        env!("ODS_VERSION"),
        option_env!("OPEN3DSCAN_BUILD_ID").unwrap_or(REVISION),
        if cfg!(feature = "experimental-t14") {
            "T14 experimental offline"
        } else {
            "T14 paused"
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn capture_release_never_silently_substitutes_mock_data() {
        assert_eq!(select_backend(false, false, false), Ok(BackendMode::Live));
        assert_eq!(select_backend(false, true, false), Ok(BackendMode::Live));
    }

    #[test]
    fn mock_and_smoke_test_modes_are_explicit_and_unambiguous() {
        assert_eq!(select_backend(true, false, false), Ok(BackendMode::Mock));
        assert_eq!(select_backend(false, false, true), Ok(BackendMode::Mock));
        assert_eq!(select_backend(false, true, true), Ok(BackendMode::Live));
        assert!(select_backend(true, true, false).is_err());
    }

    #[test]
    fn release_identity_names_capture_scope_and_stable_fusion() {
        let identity = version();
        let build = include_str!("../build-number.txt").trim();
        let display = format!(
            "{}.{} · Build {build}",
            env!("CARGO_PKG_VERSION_MAJOR"),
            env!("CARGO_PKG_VERSION_MINOR")
        );
        assert_eq!(APP_VERSION, display);
        assert!(identity.contains(&format!("{}+build.{build}.s", env!("CARGO_PKG_VERSION"))));
        assert!(!identity.contains("build development"));
        assert!(identity.contains("Capture RC1"));
        assert!(identity.contains("stable-uniform-cpu"));
        assert_eq!(
            identity.contains("T14 experimental offline"),
            cfg!(feature = "experimental-t14")
        );
        assert_ne!(
            identity.contains("T14 paused"),
            cfg!(feature = "experimental-t14")
        );
    }
}
