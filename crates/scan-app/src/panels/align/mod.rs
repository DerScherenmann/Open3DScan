//! Alignment workflow panel hosting two dedicated tools:
//! - [`coord_system`]: Align scan/mesh into world CAD coordinate system (X-Z plane, Y axis centered)
//! - [`multi_scan`]: Split-screen marker/point-pair alignment, auto ICP/marker registration, and merge

mod coord_system;
mod multi_scan;

use super::PanelCtx;
use crate::interaction::SinglePickMode;
use crate::ui_kit::segmented_pills;
use coord_system::CoordSystemTool;
use multi_scan::MultiScanTool;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AlignTab {
    CoordSystem,
    MultiScan,
}

pub struct AlignPanel {
    tab: AlignTab,
    coord_system: CoordSystemTool,
    multi_scan: MultiScanTool,
}

impl Default for AlignPanel {
    fn default() -> Self {
        Self {
            tab: AlignTab::CoordSystem,
            coord_system: CoordSystemTool::default(),
            multi_scan: MultiScanTool::default(),
        }
    }
}

impl AlignPanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        let tabs = [
            (AlignTab::CoordSystem, "Coordinate System"),
            (AlignTab::MultiScan, "Multi-Scan Align"),
        ];
        if let Some(next) = segmented_pills(ui, self.tab, &tabs) {
            self.tab = next;
            ctx.interaction.single_pick_mode = SinglePickMode::None;
            ctx.interaction.preview_transform = None;
            if next == AlignTab::CoordSystem {
                ctx.interaction.split_align.active = false;
            }
        }
        ui.add_space(8.0);

        match self.tab {
            AlignTab::CoordSystem => self.coord_system.ui(ui, ctx),
            AlignTab::MultiScan => self.multi_scan.ui(ui, ctx),
        }
    }
}
