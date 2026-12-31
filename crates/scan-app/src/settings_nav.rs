// Hardware preference never overrides presentation compatibility.
pub fn select(cards: &[(u32, u32, bool, u8)], wanted: Option<(u32, u32)>) -> Option<usize> {
    cards
        .iter()
        .enumerate()
        .filter(|(_, c)| c.2)
        .max_by_key(|(i, c)| (Some((c.0, c.1)) == wanted, c.3, std::cmp::Reverse(*i)))
        .map(|(i, _)| i)
}
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Page {
    Look,
    Language,
    Navigation,
    Hotkeys,
    Scanner,
    Hardware,
    Calibration,
    Performance,
    Storage,
    Gpu,
    System,
    About,
}
impl Page {
    pub const ALL: [Self; 12] = [
        Self::Look,
        Self::Language,
        Self::Navigation,
        Self::Hotkeys,
        Self::Scanner,
        Self::Hardware,
        Self::Calibration,
        Self::Performance,
        Self::Storage,
        Self::Gpu,
        Self::System,
        Self::About,
    ];
    pub fn caption(self, de: bool) -> &'static str {
        let t = |a: &'static str, b: &'static str| if de { a } else { b };
        match self {
            Page::Look => t("Darstellung", "Appearance"),
            Page::Language => t("Sprache", "Language"),
            Page::Navigation => t("3D-Navigation", "3D navigation"),
            Page::Hotkeys => "Hotkeys",
            Page::Calibration => t("Kalibrierung", "Calibration"),
            Page::Scanner => t("Scanner", "Scanners"),
            Page::Hardware => "Hardware",
            Page::Performance => t("Leistung", "Performance"),
            Page::Storage => t("SSD-Speicher", "SSD storage"),
            Page::Gpu => t("Grafik & GPU", "Graphics & GPU"),
            Page::System => t("Systeminfo", "System info"),
            Page::About => t("Über Open3DScan", "About Open3DScan"),
        }
    }

    pub fn group(self, de: bool) -> &'static str {
        match self {
            Self::Scanner | Self::Hardware | Self::Calibration | Self::Performance | Self::Storage | Self::Gpu => "HARDWARE",
            Self::System | Self::About => "INFORMATION",
            _ if de => "OBERFLÄCHE",
            _ => "INTERFACE",
        }
    }

    pub fn matches(self, query: &str) -> bool {
        let tags = match self {
            Self::Look => {
                "design darstellung erscheinungsbild appearance theme kontrast contrast schriftgröße größe scale zoom kompakt compact oberfläche werkzeugdarstellung werkzeugfenster schwebend floating docked angedockt tool inspector"
            }
            Self::Language => "sprache language deutsch english englisch german international",
            Self::Navigation => {
                "3d-navigation 3d navigation maus mouse buttons drehen schwenken pan zoom orbit cad"
            }
            Self::Hotkeys => "hotkeys shortcuts tastatur tastenkürzel keyboard kurzbefehle",
            Self::Hardware => "hardware scanner ersteinrichtung einrichtungsassistent setup install installation rechte permissions udev polkit autosuspend usb video hidraw raptor",
            Self::Calibration => {
                "kalibrierung calibration cbr1 versionen versions werkseinstellung factory laser kamera rms"
            }
            Self::Scanner => {
                "scanner scanners geräte devices tastenbelegung buttons profil profile belichtung exposure gain verstärkung tracking scanmodus usb raptor"
            }
            Self::Storage => "ssd-auslagerung & wiederherstellung ssd offload & recovery pagefile backup sicherung speicherplatz limit gib bereinigen clean up cleanup temporär temporary budget",
            Self::Performance => {
                "leistung performance vorschau preview hardware notebook workstation schieberegler slider profil profilwahl mesh raw voxel fps aufnahme capture klassisch classic laser+ high-end"
            }
            Self::Gpu => {
                "grafik & gpu graphics & gpu grafikprozessor amd intel nvidia cpu vulkan pipeline adapter berechnung compute 3d scan ansicht renderer kurztest benchmark"
            }
            Self::System => {
                "systeminfo system info system diagnose diagnostics driver treiber hardware version gpu information"
            }
            Self::About => "über open3dscan about open3dscan mitwirkende credits contributors version buildnummer build number lizenz license git github",
        };
        let query = query.trim().to_lowercase();
        tags.contains(&query) || [true, false].into_iter().any(|de| {
            self.caption(de).to_lowercase().contains(&query)
                || self.group(de).to_lowercase().contains(&query)
        })
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn exact_adapter_requires_surface_and_both_ids() {
        let cards = [
            (0x1002, 12, true, 1),
            (0x10de, 4, false, 3),
            (0x10de, 5, true, 2),
        ];
        assert_eq!(select(&cards, Some((0x1002, 12))), Some(0));
        assert_eq!(select(&cards, Some((0x10de, 4))), Some(2));
        assert_eq!(select(&cards, Some((0x8086, 5))), Some(2));
        assert_eq!(select(&[(0, 1, false, 2)], None), None);
    }
    #[test]
    fn ssd_storage_is_searchable_in_both_languages() {
        for query in ["Auslagerung", "Pagefile", "SSD", "Wiederherstellung", "Recovery", "Bereinigen", "Clean up"] {
            assert!(Page::ALL.iter().any(|page| page.matches(query)), "{query}");
        }
    }

    #[test]
    fn about_is_searchable_in_both_languages() {
        for word in ["Über", "About", "Credits", "Mitwirkende", "Buildnummer", "Lizenz"] {
            assert!(Page::ALL.iter().any(|p| p.matches(word) && p.matches("credits")), "{word}");
        }
    }

    #[test]
    fn capture_profiles_are_searchable_in_both_languages() {
        for word in ["Laser+", "High-End", "Klassisch", "Classic", "Aufnahme", "Capture"] {
            assert!(Page::Performance.matches(word), "{word}");
        }
    }

    #[test]
    fn search_matches_every_visible_page_label() {
        for page in Page::ALL {
            for de in [true, false] {
                assert!(page.matches(page.caption(de)));
                assert!(!page.group(de).is_empty());
            }
        }
        assert!(
            Page::ALL
                .iter()
                .any(|p| p.matches("Tastenbelegung") && p.matches("scanner"))
        );
        for (page, labels) in [
            (Page::Look, ["Darstellung", "Appearance"]),
            (Page::Language, ["Sprache", "Language"]),
            (Page::Gpu, ["Grafik & GPU", "Graphics & GPU"]),
            (Page::System, ["Systeminfo", "System info"]),
        ] {
            for label in labels {
                assert!(page.matches(label), "{label}");
            }
        }
    }

    #[test]
    fn search_is_bilingual_and_finds_vendor() {
        for q in [
            "3D-Navigation",
            "3D navigation",
            "Hotkeys",
            "Kalibrierung",
            "Calibration",
            "CBR1",
        ] {
            assert!(Page::ALL.iter().any(|p| p.matches(q)), "{q}");
        }
        assert!(
            Page::ALL.iter().any(|p| p.matches("Leistung")
                && p.matches("Vorschau")
                && p.matches("performance"))
        );
        assert!(Page::Gpu.matches(" NVIDIA "));
        assert!(Page::Gpu.matches("Kurztest") && Page::Gpu.matches("benchmark"));
        assert!(Page::Hardware.matches("udev") && Page::Hardware.matches("Ersteinrichtung"));
        assert!(Page::Look.matches("größe"));
        assert!(Page::Language.matches("language"));
        assert!(!Page::Language.matches("driver"));
    }
}
