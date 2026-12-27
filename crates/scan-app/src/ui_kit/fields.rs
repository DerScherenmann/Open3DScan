//! Studio parameter editors. Callers own values, localization and command validation.
//! Editors return `true` on change; compose inline numbers and vectors in a wrapped row.

use egui::{Ui, emath::Numeric};
use std::ops::RangeInclusive;

/// Same visual hierarchy in docked and floating inspectors.
pub fn step(ui: &mut Ui, title: &str, body: impl FnOnce(&mut Ui)) {
    super::card(ui, |ui| {
        super::section_title(ui, title);
        ui.add_space(2.);
        body(ui);
    });
}

/// Bounded drag input. The suffix is display-only, including any leading space.
pub fn number<T: Numeric>(
    ui: &mut Ui,
    value: &mut T,
    bounds: RangeInclusive<T>,
    speed: f64,
    suffix: &str,
) -> bool {
    ui.add(
        egui::DragValue::new(value)
            .speed(speed)
            .range(bounds)
            .suffix(suffix),
    )
    .changed()
}

/// Independent components with a shared domain and per-axis units or labels.
pub fn vector<T: Numeric, const N: usize>(
    ui: &mut Ui,
    values: &mut [T; N],
    bounds: RangeInclusive<T>,
    speed: f64,
    suffixes: [&str; N],
) -> bool {
    let mut changed = false;
    for (value, suffix) in values.iter_mut().zip(suffixes) {
        changed |= number(ui, value, bounds.clone(), speed, suffix);
    }
    changed
}

/// Inclusive low/high pair. Normalize reversed inputs, then constrain edits to avoid crossing.
pub fn range<T: Numeric>(
    ui: &mut Ui,
    values: &mut [T; 2],
    bounds: RangeInclusive<T>,
    speed: f64,
    suffix: &str,
) -> bool {
    let before = *values;
    for value in values.iter_mut() {
        if *value < *bounds.start() {
            *value = *bounds.start();
        } else if *value > *bounds.end() {
            *value = *bounds.end();
        }
    }
    if values[0] > values[1] {
        values.swap(0, 1);
    }
    let [low, high] = values;
    ui.horizontal_wrapped(|ui| {
        number(ui, low, *bounds.start()..=*high, speed, suffix);
        ui.label("–");
        number(ui, high, *low..=*bounds.end(), speed, suffix);
    });
    *values != before
}

/// Reuse the Studio disclosure card; supply a stable, language-independent ID.
pub use super::collapsible_card as advanced;
pub use super::labeled_slider as slider;

/// Checkbox with a localized caption.
pub fn toggle(ui: &mut Ui, value: &mut bool, label: &str) -> bool {
    ui.checkbox(value, label).changed()
}

/// Radio choices in the current layout, suitable for long captions.
pub fn choice<T: Copy + PartialEq>(ui: &mut Ui, value: &mut T, options: &[(T, &str)]) -> bool {
    let mut changed = false;
    for &(option, label) in options {
        changed |= ui.radio_value(value, option, label).changed();
    }
    changed
}

/// Compact alternative to radio choices for short captions.
pub fn segment<T: Copy + PartialEq>(ui: &mut Ui, value: &mut T, options: &[(T, &str)]) -> bool {
    if let Some(next) = super::segmented_pills(ui, *value, options)
        && next != *value
    {
        *value = next;
        return true;
    }
    false
}

/// Opaque sRGB swatch, without conversion to linear or premultiplied components.
pub fn color(ui: &mut Ui, label: &str, srgb: &mut [u8; 3]) -> bool {
    ui.horizontal_wrapped(|ui| {
        ui.label(label);
        ui.color_edit_button_srgb(srgb).changed()
    })
    .inner
}

/// Pick by project and node ID, clearing stale choices without selecting a fallback.
/// Pass only the nodes eligible for this operation.
pub fn object_picker<'a>(
    ui: &mut Ui,
    id: &str,
    value: &mut Option<(u64, scan_api::SceneNodeId)>,
    placeholder: &str,
    epoch: u64,
    nodes: impl Iterator<Item = &'a scan_api::SceneNode> + Clone,
) -> bool {
    let before = *value;
    let selected = before.and_then(|key| nodes.clone().find(|node| key == (epoch, node.id)));
    if selected.is_none() {
        *value = None;
    }
    egui::ComboBox::from_id_salt(id)
        .width(ui.available_width())
        .selected_text(selected.map_or(placeholder, |node| node.name.as_str()))
        .show_ui(ui, |ui| {
            for node in nodes {
                ui.push_id((epoch, node.id.0), |ui| {
                    ui.selectable_value(
                        value,
                        Some((epoch, node.id)),
                        format!("{} · #{}", node.name, node.id.0),
                    );
                });
            }
        });
    before != *value
}

/// Keep the user's raw input intact; validate extensions and resolve paths in the panel.
pub fn file_path(ui: &mut Ui, label: &str, value: &mut String, hint: &str) -> bool {
    let label = ui.label(label);
    ui.add(
        egui::TextEdit::singleline(value)
            .desired_width(f32::INFINITY)
            .hint_text(hint),
    )
    .labelled_by(label.id)
    .changed()
}

/// Inline feedback for an invalid or incomplete field, not a command guard.
pub fn validation(ui: &mut Ui, message: &str) {
    ui.colored_label(ui.visuals().warn_fg_color, message);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn range_orders_endpoints_but_vector_preserves_independent_insets() {
        egui::__run_test_ui(|ui| {
            let mut insets = [4.0_f32, 1.0];
            assert!(!vector(
                ui,
                &mut insets,
                0.0..=50.0,
                0.05,
                [" mm ↧", " mm ↥"]
            ));
            assert_eq!(insets, [4.0, 1.0]);
            assert!(range(ui, &mut insets, 0.0..=50.0, 0.05, " mm"));
            assert_eq!(insets, [1.0, 4.0]);
            let mut out = [60, 75];
            assert!(range(ui, &mut out, 0..=50, 1.0, ""));
            assert_eq!(out, [50, 50]);
            assert!(!range(ui, &mut insets, 0.0..=50.0, 0.05, " mm"));
        });
    }

    #[test]
    fn rendering_fields_does_not_change_the_recipe_or_select_a_missing_object() {
        egui::__run_test_ui(|ui| {
            let mut active = true;
            let mut axis = 1;
            let mut rgb = [128, 40, 0];
            let mut path = String::from("part.stp");
            let mut reference = Some((1, scan_api::SceneNodeId(3)));
            let mut offset = 1.5;
            let width = ui.spacing().slider_width;
            assert!(!slider(ui, "Offset", &mut offset, -2.0..=2.0, |v| format!(
                "{v} mm"
            )));
            assert_eq!(width, ui.spacing().slider_width);
            assert!(!toggle(ui, &mut active, "Active"));
            assert!(!choice(ui, &mut axis, &[(0, "A"), (1, "B")]));
            assert!(!segment(ui, &mut axis, &[(0, "X"), (1, "Y")]));
            assert!(!color(ui, "Color", &mut rgb));
            assert!(!file_path(ui, "STEP", &mut path, "part.step"));
            assert!(object_picker(
                ui,
                "reference",
                &mut reference,
                "Pick",
                2,
                std::iter::empty()
            ));
            assert_eq!(reference, None);
            assert_eq!(
                (active, axis, rgb, path.as_str(), offset),
                (true, 1, [128, 40, 0], "part.stp", 1.5)
            );
            let mut rendered = false;
            advanced(ui, "recipe", "Advanced", true, |ui| {
                validation(ui, "Pick a reference");
                rendered = true;
            });
            assert!(rendered);
        });
    }
}
