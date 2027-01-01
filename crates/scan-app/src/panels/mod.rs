//! Modular workflow and dock panels for `raptor-app`.

pub mod align;
pub mod benchmark;
pub mod calibration;
pub mod camera_pip;
pub mod edit;
pub mod export;
pub mod file_dialog;
pub mod mesh;
pub mod metrology;
pub mod presets;
pub mod scan;
pub mod scene_tree;
pub mod status_console;
pub mod texture;

use scan_api::{AppStateSnapshot, SceneNodeId, UiCommand};

use crate::icons::Icon;
use crate::interaction::ViewportInteraction;

fn support_weighting(ui: &mut egui::Ui, de: bool, supported: &mut bool) {
    ui.checkbox(supported, if de {
        "Nach Messstützung gewichten"
    } else {
        "Weight by measurement support"
    }).on_hover_text(if de {
        "Mischt radiale und gleichmäßige Gewichtung je nach lokaler Ebenenstützung. Schließt keine Messungen aus."
    } else {
        "Blends radial and uniform weights based on local plane support. Does not exclude measurements."
    });
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WorkflowStage {
    Scan,
    Edit,
    Align,
    Mesh,
    Texture,
    Metrology,
    Export,
}

/// A workspace is a boundary for controls, not a document or a scene node.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Workspace {
    Scan,
    Studio,
    Export,
    Calibration,
}

impl WorkflowStage {
    pub fn workspace(self) -> Workspace {
        match self {
            Self::Scan => Workspace::Scan,
            Self::Export => Workspace::Export,
            Self::Edit | Self::Align | Self::Mesh | Self::Texture | Self::Metrology => Workspace::Studio,
        }
    }
    pub const ALL: [Self; 7] = [
        Self::Scan,
        Self::Edit,
        Self::Align,
        Self::Mesh,
        Self::Texture,
        Self::Metrology,
        Self::Export,
    ];

    pub fn short_label(self) -> &'static str {
        match self {
            Self::Scan => "Scan",
            Self::Edit => "Cloud",
            Self::Align => "Align",
            Self::Mesh => "Mesh",
            Self::Texture => "Texture",
            Self::Metrology => "Metrology",
            Self::Export => "Export",
        }
    }

    pub fn full_title(self) -> &'static str {
        match self {
            Self::Scan => "Live Capture",
            Self::Edit => "Edit and fuse point clouds",
            Self::Align => "Multi-Scan Alignment",
            Self::Mesh => "Meshing & Repair",
            Self::Texture => "UV & Texturing",
            Self::Metrology => "Metrology & CAD",
            Self::Export => "Project & Export",
        }
    }

    pub fn icon(self) -> Icon {
        match self {
            Self::Scan => Icon::Scan,
            Self::Edit => Icon::Edit,
            Self::Align => Icon::Align,
            Self::Mesh => Icon::Mesh,
            Self::Texture => Icon::Texture,
            Self::Metrology => Icon::Metrology,
            Self::Export => Icon::Export,
        }
    }

    pub fn step_number(self) -> usize {
        match self {
            Self::Scan => 1,
            Self::Edit => 2,
            Self::Align => 3,
            Self::Mesh => 4,
            Self::Texture => 5,
            Self::Metrology => 6,
            Self::Export => 7,
        }
    }
}

/// Shared read-only snapshot + command sink passed to workflow inspector panels.
pub struct PanelCtx<'a> {
    pub snap: &'a AppStateSnapshot,
    pub commands: &'a mut Vec<UiCommand>,
    pub fit_node: &'a mut Option<SceneNodeId>,
    pub selected_points: usize,
    pub interaction: &'a mut ViewportInteraction,
}
