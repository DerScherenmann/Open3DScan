//! Display-only budgets: never used for acquisition, integration or final output.
/// Conservative startup heuristic, not a measured scanner throughput rating.
pub fn recommend(threads: usize, ram_gib: u64, discrete: bool, mobile: bool) -> u8 {
    if threads == 0 || ram_gib == 0 {
        2
    } else if threads <= 4 || ram_gib < 10 {
        1
    } else if !discrete || threads < 8 || ram_gib < 14 {
        2
    } else if mobile || threads < 12 || ram_gib < 28 {
        3
    } else if threads >= 24 && ram_gib >= 56 {
        5
    } else {
        4
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    pub level: u8,
    pub scale: u8,
    pub delay_ms: u64,
    pub mesh_pct: u64,
}
impl Profile {
    pub fn mesh_ms(self, base: u64) -> u64 {
        base * self.mesh_pct / 100
    }
}
/// Zero selects the hardware recommendation; invalid persisted values also use Auto.
pub fn profile(requested: u8, auto: u8) -> Profile {
    let level = if (1..=5).contains(&requested) {
        requested
    } else {
        auto.clamp(1, 5)
    };
    let (scale, delay_ms, mesh_pct) = match level {
        1 => (50, 60, 300),
        2 => (65, 40, 200),
        3 => (80, 25, 150),
        4 => (100, 12, 120),
        _ => (100, 0, 100),
    };
    Profile {
        level,
        scale,
        delay_ms,
        mesh_pct,
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn hardware_defaults() {
        assert_eq!(recommend(4, 8, false, false), 1);
        assert_eq!(recommend(16, 38, true, true), 3);
        assert_eq!(recommend(16, 38, true, false), 4);
        assert_eq!(recommend(32, 64, true, false), 5);
        assert_eq!(recommend(16, 38, false, true), 2);
        assert_eq!(recommend(0, 0, false, false), 2);
    }
}
#[test]
fn preview_cost_and_overrides() {
    let profiles = (1..=5).map(|i| profile(i, 3)).collect::<Vec<_>>();
    assert!(profiles.windows(2).all(|p| p[0].scale <= p[1].scale
        && p[0].delay_ms > p[1].delay_ms
        && p[0].mesh_pct >= p[1].mesh_pct));
    assert_eq!(profile(0, 3), profiles[2]);
    assert_eq!(profile(255, 2), profiles[1]);
    assert_eq!(profile(5, 1).scale, 100);
    assert_eq!(profile(5, 1).mesh_pct, 100);
    assert_eq!(profile(1, 5).mesh_ms(120), 360);
}
