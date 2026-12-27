//! Alignment workflow panel hosting two dedicated tools:
//! - [`coord_system`]: Align scan/mesh into world CAD coordinate system (X-Z plane, Y axis centered)
//! - [`multi_scan`]: Split-screen marker/point-pair alignment, auto ICP/marker registration, and merge

mod coord_system;
mod multi_scan;
#[cfg(test)]
mod tests;

use super::PanelCtx;
use crate::app::ribbon::catalog::Tool;
use coord_system::CoordSystemTool;
use multi_scan::MultiScanTool;
use serde_json::{Value, json};

fn text(de: bool) -> impl Fn(&'static str, &'static str) -> &'static str {
    move |german, english| if de { german } else { english }
}

#[derive(Default)]
pub struct AlignPanel {
    coord_system: CoordSystemTool,
    multi_scan: MultiScanTool,
}

impl AlignPanel {
    pub(crate) fn parameters(&self, tool: Tool) -> Value {
        match tool {
            Tool::Coordinates | Tool::Base | Tool::Transform => self.coord_system.parameters(tool),
            Tool::Multi | Tool::Register | Tool::Merge => self.multi_scan.parameters(tool),
            _ => json!({}),
        }
    }

    pub(crate) fn restore(&mut self, tool: Tool, v: &Value) -> bool {
        let Some(obj) = v.as_object() else {
            return false;
        };
        match tool {
            Tool::Coordinates | Tool::Base | Tool::Transform => {
                self.coord_system.restore(tool, v, obj.len())
            }
            Tool::Multi | Tool::Register | Tool::Merge => {
                self.multi_scan.restore(tool, v, obj.len())
            }
            _ => false,
        }
    }

    pub(crate) fn operation_ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        tool: Tool,
        de: bool,
    ) {
        match tool {
            Tool::Coordinates | Tool::Base | Tool::Transform => {
                self.coord_system.ui(ui, ctx, tool, de)
            }
            Tool::Multi | Tool::Register | Tool::Merge => self.multi_scan.ui(ui, ctx, tool, de),
            _ => {}
        }
    }

    // Multi-scan workflows commit from their own step-specific buttons.
    pub(crate) fn apply_operation(&mut self, ctx: &mut PanelCtx<'_>, tool: Tool) -> bool {
        self.coord_system.apply(ctx, tool)
    }

    pub(crate) fn cancel_operation(&mut self, tool: Tool, ctx: &mut PanelCtx<'_>) {
        match tool {
            Tool::Coordinates | Tool::Base | Tool::Transform => self.coord_system.cancel(ctx, tool),
            Tool::Multi => {
                ctx.interaction.split_align.active = false;
                ctx.interaction.split_align.clear_picks();
            }
            _ => {}
        }
    }
}
