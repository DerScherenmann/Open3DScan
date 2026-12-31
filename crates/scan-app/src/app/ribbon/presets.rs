//! User templates contain only the validated parameter object supplied by a tool.
use super::{ACCENT_CYAN, RichText, STATUS_RED, Tool, Ui};
use crate::preferences::{config_path, save_atomic};
use serde_json::Value;
use std::{
    collections::BTreeMap,
    fs, io,
    path::{Path, PathBuf},
};

type Items = BTreeMap<String, BTreeMap<String, Value>>;
struct Library {
    path: Option<PathBuf>,
    items: Items,
}
impl Library {
    fn read(path: &Path) -> io::Result<Items> {
        match fs::read(path) {
            Ok(bytes) => {
                let mut items: Items = serde_json::from_slice(&bytes)?;
                // Normalize old recipes before comparing a loaded draft with its name.
                if let Some(group) = items.get_mut(Tool::Cylinder.key()) {
                    for recipe in group.values_mut().filter_map(Value::as_object_mut) {
                        recipe.entry("search").or_insert_with(|| {
                            serde_json::json!({"multi":false,"automatic":0})
                        });
                    }
                }
                if let Some(group) = items.get_mut(Tool::FusionCloud.key()) {
                    for recipe in group.values_mut().filter_map(Value::as_object_mut) {
                        recipe.entry("local_normals").or_insert(Value::Bool(false));
                    }
                }
                Ok(items)
            }
            Err(err) if err.kind() == io::ErrorKind::NotFound => Ok(Items::new()),
            Err(err) => Err(err),
        }
    }
    fn load(path: Option<PathBuf>) -> Self {
        let items = path
            .as_deref()
            .and_then(|p| Self::read(p).ok())
            .unwrap_or_default();
        Self { path, items }
    }
    fn change(&mut self, tool: &str, name: &str, data: Option<Value>) -> io::Result<()> {
        // Validate the captured dialog payload, not the current (possibly changed) draft.
        if tool == Tool::FusionCloud.key()
            && let Some(values) = &data
            && !crate::panels::edit::EditPanel::valid_fusion_preset(values)
        {
            return Err(io::ErrorKind::InvalidInput.into());
        }
        if tool == Tool::SolidCopy.key()
            && let Some(values) = &data
            && !crate::panels::mesh::MeshPanel::default().restore(Tool::SolidCopy, values)
        {
            return Err(io::ErrorKind::InvalidInput.into());
        }
        let path = self.path.as_ref().ok_or(io::ErrorKind::NotFound)?;
        fs::create_dir_all(path.parent().ok_or(io::ErrorKind::InvalidInput)?)?;
        // Atomic saves replace the JSON inode. Keep the sidecar stable across renames.
        let lock = fs::File::options()
            .create(true)
            .truncate(false)
            .write(true)
            .open(path.with_added_extension("lock"))?;
        lock.lock()?;
        let mut next = Self::read(path)?;
        let group = next.entry(tool.to_owned()).or_default();
        let name = name.trim();
        if let Some(values) = data {
            if name.is_empty()
                || name.chars().any(char::is_control)
                || name.chars().count() > 80
                || !values.is_object()
            {
                return Err(io::ErrorKind::InvalidInput.into());
            }
            if group
                .keys()
                .any(|s| s.to_lowercase() == name.to_lowercase())
            {
                return Err(io::ErrorKind::AlreadyExists.into());
            }
            group.insert(name.to_owned(), values);
        } else if group.remove(name).is_none() {
            return Err(io::ErrorKind::NotFound.into());
        }
        save_atomic(path, &serde_json::to_vec_pretty(&next)?)?;
        self.items = next;
        Ok(())
    }
}

struct Dialog {
    name: String,
    create: Option<Value>,
    focus: bool,
    error: Option<String>,
}
pub(super) struct Presets {
    library: Library,
    selected: Option<String>,
    dialog: Option<Dialog>,
}
impl Default for Presets {
    fn default() -> Self {
        Self {
            library: Library::load(
                (!cfg!(test))
                    .then(config_path)
                    .flatten()
                    .map(|p| p.with_file_name("tool-presets-v1.json")),
            ),
            selected: None,
            dialog: None,
        }
    }
}
impl Presets {
    pub fn clear(&mut self) {
        self.selected = None;
        self.dialog = None;
    }
    pub fn modal(&self) -> bool {
        self.dialog.is_some()
    }
    pub fn sync(&mut self, t: Tool, current: &Value) {
        if let Some(name) = &self.selected
            && self.library.items.get(t.key()).and_then(|g| g.get(name)) != Some(current)
        {
            self.selected = None;
        }
    }
    pub fn offer_invalid_removal(&mut self, message: &str) {
        if let Some(name) = self.selected.take() {
            self.dialog = Some(Dialog {
                name,
                create: None,
                focus: false,
                error: Some(message.into()),
            });
        }
    }
    pub fn ui(&mut self, ui: &mut Ui, t: Tool, current: &Value, de: bool, valid: bool) -> Option<Value> {
        let tr = |a, b| if de { a } else { b };
        self.sync(t, current);
        let new = tr("Neue Vorlage", "New preset");
        let mut load = None;
        ui.label(tr("Vorlage", "Preset"));
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt(("tool_preset", t))
                .width((ui.available_width() - 38.).max(80.))
                .truncate()
                .selected_text(self.selected.as_deref().unwrap_or(new))
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.selected, None, new);
                    if let Some(group) = self.library.items.get(t.key()) {
                        ui.separator();
                        for (name, data) in group {
                            if ui
                                .selectable_value(&mut self.selected, Some(name.clone()), name)
                                .clicked()
                            {
                                load = Some(data.clone());
                            }
                        }
                    }
                });
            let deleting = self.selected.is_some();
            let (sign, color, tip) = if deleting {
                ("−", STATUS_RED, tr("Vorlage löschen", "Delete preset"))
            } else {
                (
                    "+",
                    ACCENT_CYAN,
                    tr(
                        "Aktuelle Einstellungen als Vorlage speichern",
                        "Save current settings as preset",
                    ),
                )
            };
            if ui
                .add_enabled(deleting || valid,
                    egui::Button::new(RichText::new(sign).strong().color(color))
                        .min_size(egui::vec2(26., 24.)))
                .on_disabled_hover_text(tr("Zuerst ungültige Werte korrigieren", "Correct invalid values first"))
                .on_hover_text(tip)
                .clicked()
            {
                self.dialog = Some(Dialog {
                    name: self.selected.clone().unwrap_or_default(),
                    create: (!deleting).then(|| current.clone()),
                    focus: true,
                    error: None,
                });
            }
        });
        ui.separator();
        if let Some(d) = &mut self.dialog {
            let creating = d.create.is_some();
            let response =
                egui::Modal::new(egui::Id::unique("tool_template_dialog")).show(ui.ctx(), |ui| {
                    ui.set_width(310.);
                    if creating {
                        ui.heading(tr("Neue Vorlage erstellen", "Create new preset"));
                        ui.label(tr("Name der Vorlage", "Preset name"));
                        let field = ui.add(
                            egui::TextEdit::singleline(&mut d.name)
                                .char_limit(80)
                                .desired_width(300.),
                        );
                        if std::mem::take(&mut d.focus) {
                            field.request_focus();
                        }
                        if field.changed() {
                            d.error = None;
                        }
                    } else {
                        ui.heading(tr("Vorlage löschen", "Delete preset"));
                        ui.label(if de {
                            format!("„{}“ wirklich löschen?", d.name)
                        } else {
                            format!("Really delete ‘{}’?", d.name)
                        });
                    }
                    if let Some(err) = &d.error {
                        ui.colored_label(STATUS_RED, err);
                    }
                    ui.separator();
                    ui.horizontal(|ui| {
                        if ui.button(tr("Abbrechen", "Cancel")).clicked() {
                            return true;
                        }
                        let label = if creating {
                            RichText::new(tr("Speichern", "Save"))
                        } else {
                            RichText::new(tr("Löschen", "Delete")).color(STATUS_RED)
                        };
                        if ui
                            .add_enabled(!d.name.trim().is_empty(), egui::Button::new(label))
                            .clicked()
                        {
                            match self.library.change(t.key(), &d.name, d.create.clone()) {
                                Ok(()) => {
                                    self.selected = creating.then(|| d.name.trim().to_owned());
                                    return true;
                                }
                                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => {
                                    d.error = Some(
                                        tr("Vorlage bereits vorhanden", "Preset already exists")
                                            .into(),
                                    )
                                }
                                Err(e) => {
                                    d.error = Some(format!(
                                        "{}: {e}",
                                        tr("Speichern fehlgeschlagen", "Save failed")
                                    ))
                                }
                            }
                        }
                        false
                    })
                    .inner
                });
            if response.inner || response.should_close() {
                self.dialog = None;
            }
        }
        load
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    #[test]
    fn modifying_loaded_values_detaches_without_overwriting() {
        let mut presets = Presets::default();
        let t = Tool::Smooth;
        let values = json!({"iterations":5});
        presets
            .library
            .items
            .entry(t.key().to_owned())
            .or_default()
            .insert("Original".into(), values.clone());
        presets.selected = Some("Original".into());
        presets.sync(t, &values);
        assert_eq!(presets.selected.as_deref(), Some("Original"));
        presets.sync(t, &json!({"iterations":8}));
        assert_eq!(presets.selected, None);
        assert_eq!(presets.library.items[t.key()]["Original"], values);
    }

    #[test]
    fn fusion_v2_saved_radius_must_fit_the_grid() {
        use crate::panels::edit::EditPanel;
        let t = Tool::FusionCloud;
        let mut v = EditPanel::default().parameters(t);
        let path = std::env::temp_dir().join(format!("fusion-v2-{}.json", std::process::id()));
        let mut lib = Library::load(Some(path.clone()));
        v["voxel"] = json!(0.02_f32);
        v["v2"] = json!({"radius_mm":0.35, "isolated":false, "outliers":true});
        assert!(lib.change(t.key(), "Invalid", Some(v.clone())).is_err());
        v["v2"]["radius_mm"] = json!(0.16_f32);
        lib.change(t.key(), "Fine", Some(v.clone())).unwrap();
        let saved = Library::read(&path).unwrap();
        let mut panel = EditPanel::default();
        assert!(panel.restore(t, &saved[t.key()]["Fine"]));
        assert_eq!(panel.parameters(t), v);
        v["v2"]["ultra"] = json!(true);
        lib.change(t.key(), "Ultra", Some(v.clone())).unwrap();
        let saved = Library::read(&path).unwrap();
        assert!(panel.restore(t, &saved[t.key()]["Ultra"]));
        assert_eq!(panel.parameters(t), v);
        let mut bad = v.clone();
        bad["v2"]["ultra"] = json!(1);
        assert!(!panel.restore(t, &bad));
        assert_eq!(panel.parameters(t), v);
        fs::remove_file(path.with_added_extension("lock")).unwrap();
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn fusion_local_normals_legacy_keeps_name_after_load() {
        let path = std::env::temp_dir().join(format!("legacy-fusion-{}.json", std::process::id()));
        let t = Tool::FusionCloud;
        let mut old = crate::panels::edit::EditPanel::default().parameters(t);
        old.as_object_mut().unwrap().remove("local_normals");
        fs::write(&path, json!({(t.key()):{"Old":old}}).to_string()).unwrap();
        let mut presets = Presets {
            library: Library::load(Some(path.clone())),
            selected: Some("Old".into()),
            dialog: None,
        };
        fs::remove_file(path).unwrap();
        old["local_normals"] = json!(false);
        presets.sync(t, &old);
        assert_eq!(presets.selected.as_deref(), Some("Old"));
    }

    #[test]
    fn regression_legacy_cylinder_keeps_name_after_load() {
        let path = std::env::temp_dir().join(format!("legacy-cylinder-{}.json", std::process::id()));
        let old = json!({"sigma_factor":0.0,"held_radius_mm":null,"window_inset_mm":null});
        fs::write(&path, json!({"Cylinder":{"Old":old}}).to_string()).unwrap();
        let mut presets = Presets {
            library: Library::load(Some(path.clone())),
            selected: Some("Old".into()),
            dialog: None,
        };
        fs::remove_file(path).unwrap();
        let mut loaded = old;
        loaded["search"] = json!({"multi":false,"automatic":0});
        presets.sync(Tool::Cylinder, &loaded);
        assert_eq!(presets.selected.as_deref(), Some("Old"));
    }

    #[test]
    fn regression_solid_presets_must_be_reloadable() {
        use crate::panels::mesh::MeshPanel;
        let t = Tool::SolidCopy;
        let mut v = MeshPanel::default().parameters(t);
        let path = std::env::temp_dir().join(format!("solid-preset-{}.json", std::process::id()));
        let mut lib = Library::load(Some(path.clone()));
        for (i, (base, floor, valid)) in [(0., true, false), (0.79, true, false), (0.8, true, true), (0., false, true)].into_iter().enumerate() {
            v["base"] = json!(base);
            v["floor"] = json!(floor);
            let name = i.to_string();
            let result = lib.change(t.key(), &name, Some(v.clone()));
            assert_eq!(result.is_ok(), valid, "{v}");
            let saved = Library::read(&path).unwrap();
            let data = saved.get(t.key()).and_then(|group| group.get(&name));
            assert_eq!(data.is_some_and(|data| MeshPanel::default().restore(t, data)), valid);
        }
        fs::remove_file(path.with_added_extension("lock")).unwrap();
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn stale_instances_preserve_additions_and_deletions() {
        let dir = std::env::temp_dir().join(format!("preset-writers-{}", std::process::id()));
        let path = dir.join("presets.json");
        let load = || Library::load(Some(path.clone()));
        let mut a = load();
        let mut b = load();
        a.change("Clean", "A", Some(json!({}))).unwrap();
        b.change("Clean", "B", Some(json!({}))).unwrap();
        let both = load();
        a.change("Clean", "A", None).unwrap();
        b.change("Clean", "C", Some(json!({}))).unwrap();
        let latest = load();
        fs::remove_file(path.with_added_extension("lock")).unwrap();
        fs::remove_file(path).unwrap();
        fs::remove_dir(dir).unwrap();
        assert_eq!(both.items["Clean"].len(), 2);
        assert_eq!(
            latest.items["Clean"],
            BTreeMap::from([("B".into(), json!({})), ("C".into(), json!({}))])
        );
    }

    #[test]
    fn names_and_data_are_local_to_each_operation() {
        let path = std::env::temp_dir().join(format!("studio-presets-{}.json", std::process::id()));
        let mut lib = Library::load(Some(path.clone()));
        let values = json!({"threshold":0.125});
        assert!(lib.change("Clean", "   ", Some(values.clone())).is_err());
        lib.change("Clean", " Fein ", Some(values.clone())).unwrap();
        assert!(
            lib.change("Clean", "fein", Some(json!({"threshold":10})))
                .is_err()
        );
        lib.change("Smooth", "Fein", Some(json!({"iterations":5})))
            .unwrap();
        let mut reopened = Library::load(Some(path.clone()));
        assert_eq!(reopened.items["Clean"]["Fein"], values);
        reopened.change("Clean", "Fein", None).unwrap();
        let final_data = Library::load(Some(path.clone()));
        assert!(!final_data.items["Clean"].contains_key("Fein"));
        assert_eq!(final_data.items["Smooth"]["Fein"]["iterations"], 5);
        std::fs::write(&path, "broken").unwrap();
        assert!(reopened.change("Clean", "X", Some(values.clone())).is_err());
        let mut corrupt = Library::load(Some(path.clone()));
        assert!(corrupt.change("Clean", "X", Some(values)).is_err());
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "broken");
        std::fs::remove_file(path.with_added_extension("lock")).unwrap();
        std::fs::remove_file(path).unwrap();
    }
}
