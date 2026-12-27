use super::*;
use crate::panels::Workspace;
use crate::preferences::{config_path, save_atomic};
use egui::containers::menu::{MenuConfig, SubMenuButton};
use std::{collections::HashMap, io};

// Bare keys remain global for compatibility. Keep workspace prefixes stable
// independently of the translated names shown by the editor.
const WORKSPACES: [(Workspace, &str); 4] = [
    (Workspace::Scan, "Scan"),
    (Workspace::Studio, "Studio"),
    (Workspace::Export, "Export"),
    (Workspace::Calibration, "Calibration"),
];

type Scope = Option<Workspace>;
type Lists = HashMap<Scope, Vec<Tool>>;

fn allowed(t: Tool, scope: Scope) -> bool {
    t.workspace() != Some(Workspace::Scan) || scope == Some(Workspace::Scan)
}

pub(super) struct Pins {
    lists: Lists,
    edit_global: bool,
    path: Option<PathBuf>,
    read_error: Option<io::Error>,
}
impl Default for Pins {
    fn default() -> Self {
        Self::load(
            (!cfg!(test))
                .then(config_path)
                .flatten()
                .map(|p| p.with_file_name("favorites.conf")),
        )
    }
}
impl Pins {
    fn defaults() -> Lists {
        Lists::from([(None, DEFAULT.to_vec())])
    }

    fn load(path: Option<PathBuf>) -> Self {
        let (lists, read_error) = match path.as_deref().map(Self::read) {
            Some(Ok(lists)) => (lists, None),
            Some(Err(e)) if e.kind() != io::ErrorKind::NotFound => (Self::defaults(), Some(e)),
            _ => (Self::defaults(), None),
        };
        Self {
            lists,
            edit_global: false,
            path,
            read_error,
        }
    }

    fn read(path: &std::path::Path) -> io::Result<Lists> {
        let mut lists = Lists::new();
        let invalid = io::ErrorKind::InvalidData;
        for line in std::fs::read_to_string(path)?.lines() {
            let (scope, key) = match line.split_once(':') {
                Some((prefix, key)) => {
                    let &(workspace, _) = WORKSPACES
                        .iter()
                        .find(|(_, name)| *name == prefix)
                        .ok_or(invalid)?;
                    (Some(workspace), key)
                }
                None => (None, line),
            };
            let &t = ALL.iter().find(|t| t.key() == key).ok_or(invalid)?;
            let list = lists.entry(scope).or_default();
            if !allowed(t, scope) || list.contains(&t) {
                return Err(invalid.into());
            }
            list.push(t);
        }
        Ok(lists)
    }

    fn list(&self, scope: Scope) -> &[Tool] {
        self.lists.get(&scope).map_or(&[], Vec::as_slice)
    }

    pub(super) fn visible(&self, workspace: Workspace) -> Vec<Tool> {
        let global = self.list(None);
        global
            .iter()
            .chain(
                self.list(Some(workspace))
                    .iter()
                    .filter(|t| !global.contains(t)),
            )
            .copied()
            .collect()
    }

    pub(super) fn trailing(&self, workspace: Workspace) -> Vec<Tool> {
        self.visible(workspace)
            .into_iter()
            .filter(|t| t.stage().is_none())
            .collect()
    }

    fn toggle(&mut self, scope: Scope, t: Tool) {
        if !allowed(t, scope) {
            return;
        }
        let list = self.lists.entry(scope).or_default();
        if list.contains(&t) {
            list.retain(|&x| x != t)
        } else {
            list.push(t)
        }
    }

    fn save(&self) -> io::Result<()> {
        if let Some(err) = &self.read_error {
            return Err(io::Error::new(err.kind(), err.to_string()));
        }
        if cfg!(test) && self.path.is_none() {
            return Ok(());
        }
        let mut lines: Vec<_> = self.list(None).iter().map(|t| t.key().to_owned()).collect();
        for (workspace, prefix) in WORKSPACES {
            for t in self.list(Some(workspace)) {
                lines.push(format!("{prefix}:{}", t.key()));
            }
        }
        save_atomic(
            self.path.as_ref().ok_or(io::ErrorKind::NotFound)?,
            lines.join("\n").as_bytes(),
        )
    }
}
impl RaptorStudioApp {
    fn persist(&mut self, ui: &Ui) {
        if let Err(e) = self.ribbon.pins.save() {
            self.toasts.push(Toast {
                level: LogLevel::Warn,
                message: format!(
                    "{}: {e}",
                    self.settings
                        .tr("Favoriten nicht gespeichert", "Favorites not saved")
                ),
                created: Instant::now(),
            });
        }
        ui.ctx().request_repaint();
    }
    fn reset_button(&mut self, ui: &mut Ui) {
        if ui
            .button(
                self.settings
                    .tr("Auf Standard zurücksetzen", "Reset to defaults"),
            )
            .on_hover_text(self.settings.tr(
                "Globale Favoriten und alle Arbeitsbereiche zurücksetzen",
                "Reset global favorites and all workspaces",
            ))
            .clicked()
        {
            self.ribbon.pins.lists = Pins::defaults();
            self.persist(ui);
        }
    }
    pub(super) fn menu(
        &mut self,
        resp: &Response,
        items: &[Tool],
        s: &AppStateSnapshot,
        action: &mut Option<Tool>,
    ) {
        let global = items == ALL;
        if resp.clicked() {
            self.ribbon.query.clear();
        }
        Popup::menu(resp)
            .close_behavior(PopupCloseBehavior::CloseOnClickOutside)
            .show(|ui| {
                ui.set_width(286.);
                if global {
                    let search = ui.add(
                        egui::TextEdit::singleline(&mut self.ribbon.query)
                            .desired_width(280.)
                            .hint_text(
                                self.settings
                                    .tr("Alle Werkzeuge durchsuchen", "Search all tools"),
                            ),
                    );
                    if resp.clicked() {
                        search.request_focus();
                    }
                    ui.separator();
                }
                let query = if global {
                    self.ribbon.query.trim().to_lowercase()
                } else {
                    String::new()
                };
                ScrollArea::vertical()
                    .max_height((ui.ctx().content_rect().height() - 230.).clamp(120., 480.))
                    .show(ui, |ui| {
                        let mut any = false;
                        for &t in items {
                            if !allowed(t, Some(self.stage.workspace())) {
                                continue;
                            }
                            let item = t.item();
                            if ![item.label.0, item.label.1]
                                .iter()
                                .any(|name| name.to_lowercase().contains(&query))
                            {
                                continue;
                            }
                            any = true;
                            ui.push_id(
                                (
                                    t,
                                    s.project_epoch,
                                    s.active_node,
                                    s.timelines
                                        .iter()
                                        .find(|v| Some(v.node) == s.active_node)
                                        .map(|v| v.cursor),
                                ),
                                |ui| self.catalog_row(ui, t, s, action),
                            );
                        }
                        if !any {
                            ui.label(self.settings.tr("Keine Treffer", "No results"));
                        }
                    });
            });
    }
    fn catalog_row(
        &mut self,
        ui: &mut Ui,
        t: Tool,
        s: &AppStateSnapshot,
        action: &mut Option<Tool>,
    ) {
        let item = t.item();
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 3.;
            let local = Some(self.stage.workspace());
            let global_pin = self.ribbon.pins.list(None).contains(&t);
            let local_pin = self.ribbon.pins.list(local).contains(&t);
            let pinned = global_pin || local_pin;
            let scope = if global_pin || (!local_pin && t.workspace().is_none()) {
                None
            } else {
                local
            };
            let reason = self.missing(t, s);
            let label = self.text(item.label);
            let main = ui.add_enabled(
                reason.is_none(),
                Button::new(label).min_size(vec2(216., 24.)),
            );
            if main.clicked() {
                *action = Some(t);
                ui.close();
            }
            main.on_hover_text(self.text(item.tip))
                .on_disabled_hover_text(reason.unwrap_or_default());
            let (mark, _) = ui.allocate_exact_size(vec2(14., 22.), Sense::hover());
            if pinned {
                ui.painter().text(
                    mark.center(),
                    Align2::CENTER_CENTER,
                    "★",
                    FontId::proportional(14.),
                    ACCENT_CYAN,
                );
            }
            SubMenuButton::new("⋯")
                .config(MenuConfig::new().close_behavior(PopupCloseBehavior::CloseOnClickOutside))
                .ui(ui, |ui| {
                    ui.set_min_width(212.);
                    ui.strong(label);
                    ui.label(self.scope_name(scope));
                    let toggle = if pinned {
                        self.settings
                            .tr("Aus Favoriten entfernen", "Remove from favorites")
                    } else {
                        self.settings
                            .tr("Zu Favoriten hinzufügen", "Add to favorites")
                    };
                    if ui.button(toggle).clicked() {
                        self.ribbon.pins.toggle(scope, t);
                        self.persist(ui);
                    }
                    ui.separator();
                    if ui
                        .button(self.settings.tr("Favoriten bearbeiten", "Edit favorites"))
                        .clicked()
                    {
                        self.ribbon.pins.edit_global = scope.is_none();
                        self.ribbon.editing = true;
                        Popup::close_all(ui.ctx());
                    }
                    self.reset_button(ui);
                });
        });
    }

    fn scope_name(&self, scope: Scope) -> &'static str {
        match scope {
            None => "Global",
            Some(Workspace::Scan) => "Scan",
            Some(Workspace::Studio) => "Studio",
            Some(Workspace::Export) => "Export",
            Some(Workspace::Calibration) => self.settings.tr("Kalibrierung", "Calibration"),
        }
    }

    pub(super) fn edit_favorites(&mut self, ctx: &egui::Context) {
        let mut open = self.ribbon.editing;
        if !open {
            return;
        }
        egui::Window::new(self.settings.tr("Favoriten bearbeiten", "Edit favorites"))
            .open(&mut open)
            .default_pos(ctx.content_rect().center() - vec2(165., 160.))
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                let local = Some(self.stage.workspace());
                ui.horizontal(|ui| {
                    ui.label(self.settings.tr("Geltungsbereich:", "Scope:"));
                    for scope in [None, local] {
                        let name = self.scope_name(scope);
                        ui.selectable_value(
                            &mut self.ribbon.pins.edit_global,
                            scope.is_none(),
                            name,
                        );
                    }
                });
                let scope = if self.ribbon.pins.edit_global {
                    None
                } else {
                    local
                };
                self.reset_button(ui);
                ui.separator();
                ScrollArea::vertical()
                    .id_salt(scope)
                    .max_height(430.)
                    .show(ui, |ui| {
                        let list = self.ribbon.pins.list(scope).to_vec();
                        for (i, &t) in list
                            .iter()
                            .chain(
                                ALL.iter()
                                    .filter(|&&t| allowed(t, scope) && !list.contains(&t)),
                            )
                            .enumerate()
                        {
                            ui.push_id((scope, t), |ui| {
                                ui.horizontal(|ui| {
                                    let mut pinned = i < list.len();
                                    if ui
                                        .allocate_ui(vec2(225., 24.), |ui| {
                                            ui.checkbox(&mut pinned, self.text(t.item().label))
                                        })
                                        .inner
                                        .changed()
                                    {
                                        self.ribbon.pins.toggle(scope, t);
                                        self.persist(ui);
                                    }
                                    if i < list.len() {
                                        for (symbol, to) in
                                            [("↑", i.saturating_sub(1)), ("↓", i + 1)]
                                        {
                                            if ui
                                                .add_enabled(
                                                    i != to && to < list.len(),
                                                    Button::new(symbol),
                                                )
                                                .clicked()
                                            {
                                                self.ribbon
                                                    .pins
                                                    .lists
                                                    .entry(scope)
                                                    .or_default()
                                                    .swap(i, to);
                                                self.persist(ui);
                                            }
                                        }
                                    }
                                })
                            });
                        }
                    });
            });
        self.ribbon.editing = open;
    }
}

#[test]
fn group_tiles_promote_only_their_own_pins_in_scope_order() {
    use Tool::*;
    let mut pins = Pins::default();
    let studio = Some(Workspace::Studio);
    pins.toggle(None, Quality);
    for t in [Islands, Quality, Floor, Lasso, Smooth] {
        pins.toggle(studio, t);
    }
    let visible = pins.visible(Workspace::Studio);
    let edit = groups(WorkflowStage::Edit);
    let (tiles, menu) = edit[2].contents(&visible);
    assert_eq!(tiles, [Outliers, Balance, Floor, Quality, Islands]);
    assert_eq!(menu, [Outliers, Balance, Floor, Islands, Quality]);
    assert_eq!(edit[1].contents(&visible).0, [BoxPick, Selection, Lasso]);
    assert_eq!(edit[0].contents(&visible).0, [FusionCloud, CloneCloud]);
    assert_eq!(Smooth.stage(), Some(WorkflowStage::Mesh));
    assert_eq!(FusionCloud.stage(), Some(WorkflowStage::Edit));
    for group in groups(WorkflowStage::Mesh) {
        assert_eq!(group.contents(&visible).0, group.1);
    }
    pins.toggle(studio, Islands);
    let (tiles, after) = edit[2].contents(&pins.visible(Workspace::Studio));
    assert_eq!(tiles, [Outliers, Balance, Floor, Quality]);
    assert_eq!(after, menu);
}

#[test]
fn category_pins_never_occupy_the_trailing_favorites_strip() {
    let mut pins = Pins::default();
    pins.toggle(None, Tool::Quality);
    pins.toggle(Some(Workspace::Studio), Tool::Lasso);
    pins.toggle(Some(Workspace::Studio), Tool::Smooth);
    pins.toggle(Some(Workspace::Scan), Tool::ScanDiagnostics);
    for (workspace, _) in WORKSPACES {
        assert_eq!(pins.trailing(workspace), DEFAULT);
    }
}

#[test]
fn workspace_pins_round_trip_alongside_legacy_globals() {
    let path = std::env::temp_dir().join(format!("workspace-pins-{}", std::process::id()));
    std::fs::write(&path, "Grid\nGenerate\nStudio:Fit\nExport:Redo\n").unwrap();
    let pins = Pins::load(Some(path.clone()));
    assert!(pins.read_error.is_none());
    assert_eq!(
        pins.visible(Workspace::Studio),
        [Tool::Grid, Tool::Generate, Tool::Fit]
    );
    assert_eq!(
        pins.visible(Workspace::Export),
        [Tool::Grid, Tool::Generate, Tool::Redo]
    );
    assert_eq!(
        pins.visible(Workspace::Calibration),
        [Tool::Grid, Tool::Generate]
    );
    pins.save().unwrap();
    let saved = std::fs::read_to_string(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    assert_eq!(saved, "Grid\nGenerate\nStudio:Fit\nExport:Redo");
}

#[test]
fn scan_tools_are_only_available_in_the_scan_scope() {
    let mut pins = Pins::default();
    let scan = Tool::ScanDiagnostics;
    for scope in [
        None,
        Some(Workspace::Studio),
        Some(Workspace::Export),
        Some(Workspace::Calibration),
    ] {
        assert!(!allowed(scan, scope));
        pins.toggle(scope, scan);
        assert!(!pins.list(scope).contains(&scan));
    }
    pins.toggle(Some(Workspace::Scan), scan);
    for (workspace, _) in WORKSPACES {
        assert_eq!(
            pins.visible(workspace).contains(&scan),
            workspace == Workspace::Scan
        );
    }
}

#[test]
fn overlapping_pins_appear_once_and_can_be_unpinned_independently() {
    let mut pins = Pins::default();
    pins.toggle(Some(Workspace::Studio), Tool::Grid);
    assert_eq!(pins.visible(Workspace::Studio), DEFAULT);
    pins.toggle(None, Tool::Grid);
    assert_eq!(
        pins.visible(Workspace::Studio),
        [Tool::Fit, Tool::Undo, Tool::Grid]
    );
    assert_eq!(pins.visible(Workspace::Scan), [Tool::Fit, Tool::Undo]);
}

#[test]
fn pins_do_not_replace_invalid_files() {
    let path = std::env::temp_dir().join(format!("invalid-pins-{}", std::process::id()));
    for data in [
        b"\xff".as_slice(),
        b"unknown-tool",
        b"Grid\nGrid",
        b"Extra:Grid",
        b"Scan:",
        b"ScanDiagnostics",
        b"Studio:ScanDiagnostics",
        b"Studio:Grid\nStudio:Grid",
        b"Scan:Grid\nExport:unknown",
    ] {
        std::fs::write(&path, data).unwrap();
        let mut pins = Pins::load(Some(path.clone()));
        pins.toggle(None, Tool::Grid);
        let result = pins.save();
        let saved = std::fs::read(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert!(result.is_err());
        assert_eq!(saved, data);
    }
}

#[test]
fn pins_are_ordered_per_user_and_empty_is_not_reset() {
    let path = std::env::temp_dir().join(format!("ribbon-test-{}", std::process::id()));
    let load = || Pins::load(Some(path.clone()));
    let mut p = load();
    assert_eq!(p.list(None), DEFAULT);
    p.toggle(None, Tool::Grid);
    p.toggle(None, Tool::Grid);
    p.save().unwrap();
    assert_eq!(load().list(None), [Tool::Fit, Tool::Undo, Tool::Grid]);
    p.lists.clear();
    p.save().unwrap();
    assert!(load().list(None).is_empty());
    assert!(ALL.contains(&Tool::Grid));
    std::fs::remove_file(path).unwrap();
}
