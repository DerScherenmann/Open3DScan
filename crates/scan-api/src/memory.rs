//! Advisory live fusion limits. No reservation or allocation of the budget.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MemoryReading {
    pub available_mib: u64,
    pub rss_mib: u64,
}

impl MemoryReading {
    /// Max usable volume memory: available RAM minus a flat percentage margin
    /// (default 20%). `manual_mib` caps the target. Zero available pauses
    /// integration. Deliberately no mid-scan dynamics: the value only moves
    /// with the system's available memory, never with the scan's own RSS
    /// growth, and it is never halved for hypothetical extraction scratch —
    /// the adaptive field self-limits by evicting stale cells instead.
    pub fn budget(self, manual_mib: Option<u32>, reserve_pct: u8) -> u32 {
        let margin = (u128::from(self.available_mib)
            * u128::from(reserve_pct.min(100)))
        .div_ceil(100) as u64;
        let usable = self.available_mib.saturating_sub(margin);
        usable.min(u64::from(manual_mib.unwrap_or(u32::MAX))) as u32
    }

    /// None on unsupported hosts or when a required proc field is unavailable.
    pub fn read() -> Option<Self> {
        #[cfg(target_os = "linux")]
        {
            use std::fs::read_to_string;
            let available_mib = field_mib(&read_to_string("/proc/meminfo").ok()?, "MemAvailable:")?;
            let rss_mib = field_mib(&read_to_string("/proc/self/status").ok()?, "VmRSS:")?;
            let groups = read_to_string("/proc/self/cgroup").unwrap_or_default();
            let available_mib = cgroup_available(available_mib, &groups, |file| {
                read_to_string(std::path::Path::new("/sys/fs/cgroup").join(file)).ok()
            })?;
            Some(Self {
                available_mib,
                rss_mib,
            })
        }
        #[cfg(not(target_os = "linux"))]
        None
    }
}

#[cfg(target_os = "linux")]
fn field_mib(text: &str, name: &str) -> Option<u64> {
    let mut fields = text
        .lines()
        .find_map(|line| line.strip_prefix(name))?
        .split_whitespace();
    let kib = fields.next()?.parse::<u64>().ok()?;
    (fields.next()? == "kB").then_some(kib / 1024)
}

// A parent may be constrained even when the process's own group is unlimited.
// Missing v2 files leave the host estimate intact. Never ignore a known finite
// cap whose current usage is unreadable.
#[cfg(target_os = "linux")]
fn cgroup_available(
    mut available: u64,
    groups: &str,
    read: impl Fn(&std::path::Path) -> Option<String>,
) -> Option<u64> {
    use std::path::{Component, Path};
    let Some(group) = groups.lines().find_map(|s| s.strip_prefix("0::/")) else {
        return Some(available);
    };
    let path = Path::new(group);
    // Namespace-relative paths may refer to an inaccessible ancestor.
    let path = if path.components().all(|c| matches!(c, Component::Normal(_))) {
        path
    } else {
        Path::new("")
    };
    for dir in path.ancestors() {
        let Some(max) = read(&dir.join("memory.max")) else {
            continue;
        };
        if max.trim() == "max" {
            continue;
        }
        let limit = max.trim().parse::<u64>().ok()?;
        let used = read(&dir.join("memory.current"))?
            .trim()
            .parse::<u64>()
            .ok()?;
        available = available.min(limit.saturating_sub(used) / (1024 * 1024));
    }
    Some(available)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn protects_system_and_mesh_even_in_manual_mode() {
        let budget = |available_mib: u64, manual: Option<u32>, reserve_pct: u8| {
            MemoryReading { available_mib, rss_mib: 0 }.budget(manual, reserve_pct)
        };
        // Flat margin: available minus the reserve percent, no halving, no 4 GiB floor.
        assert_eq!(budget(8192, None, 20), 6553); // ceil(8192*0.2)=1639 margin -> 6553
        assert_eq!(budget(8192, Some(9999), 20), 6553);
        assert_eq!(budget(8192, Some(512), 20), 512);
        assert_eq!(budget(100, Some(512), 20), 80);
        assert_eq!(budget(4096, None, 20), 3276);
        assert_eq!(budget(25000, None, 20), 20000);
        assert_eq!(budget(25000, Some(2100), 20), 2100);
        assert_eq!(budget(25000, None, 0), 25000);
        assert_eq!(budget(u64::MAX, None, 20), u32::MAX);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn linux_reading_and_fallbacks() {
        assert_eq!(
            field_mib("MemFree: 1 kB\nMemAvailable: 3073 kB", "MemAvailable:"),
            Some(3)
        );
        assert_eq!(field_mib("VmRSS: invalid kB", "VmRSS:"), None);
        assert_eq!(field_mib("MemFree: 123 kB", "MemAvailable:"), None);
        assert!(MemoryReading::read().is_some());
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn cgroup_uses_tightest_remaining_limit() {
        let remaining = |child: &str| {
            cgroup_available(9000, "0::/parent/leaf", |path| match path.to_str()? {
                "parent/leaf/memory.max" => Some(child.to_owned()),
                "parent/leaf/memory.current" => Some("1048576".into()),
                "parent/memory.max" => Some("4194304".into()),
                "parent/memory.current" => Some("2097152".into()),
                _ => None,
            })
        };
        assert_eq!(remaining("max"), Some(2));
        assert_eq!(remaining("2097152"), Some(1));
        assert_eq!(remaining("1"), Some(0));
        assert_eq!(remaining("invalid"), None);
        assert_eq!(cgroup_available(42, "0::/", |_| None), Some(42));
    }
}
