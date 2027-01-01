//! User-editable viewport gestures and global key bindings.
use egui::{Key, PointerButton as Button};

mod ui;
pub use ui::{hotkeys, navigation};

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Navigation {
    pub(crate) orbit: Button,
    pub(crate) pan: Button,
    pub(crate) zoom: f32,
    pub(crate) orthographic: bool,
}

impl Default for Navigation {
    fn default() -> Self {
        Self {
            orbit: Button::Middle,
            pan: Button::Secondary,
            zoom: 1.0,
            orthographic: false,
        }
    }
}

const BUTTONS: [(Button, &str, &str); 5] = [
    (Button::Primary, "left", "Links"),
    (Button::Middle, "middle", "Mitte"),
    (Button::Secondary, "right", "Rechts"),
    (Button::Extra1, "extra1", "Extra 1"),
    (Button::Extra2, "extra2", "Extra 2"),
];

impl Navigation {
    fn parse(value: &str) -> Option<Self> {
        let button = |name| BUTTONS.iter().find(|b| b.1 == name).map(|b| b.0);
        let mut parts = value.split(',');
        let orbit = button(parts.next()?)?;
        let pan = button(parts.next()?)?;
        let zoom: f32 = parts.next()?.parse().ok()?;
        (parts.next().is_none() && orbit != pan && (0.1..=4.0).contains(&zoom.abs()))
            .then_some(Self { orbit, pan, zoom, orthographic: false })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Action {
    Scan,
    Edit,
    Align,
    Mesh,
    Texture,
    Metrology,
    Export,
    Save,
    SaveAs,
    Open,
    Fit,
    Reset,
    Follow,
    Grid,
    Hud,
    Console,
    Cancel,
    Delete,
    DeleteAlt,
    Undo,
    Redo,
    RedoAlt,
}

use Action::*;
const ACTIONS: &[(Action, &str, &str, &str, &str)] = &[
    (Scan, "scan", "Scan", "Scan", "1"),
    (Edit, "edit", "Cloud", "Cloud", "2"),
    (Align, "align", "Ausrichten", "Align", "3"),
    (Mesh, "mesh", "Netz", "Mesh", "4"),
    (Texture, "texture", "Textur", "Texture", "5"),
    (Metrology, "metrology", "Messtechnik", "Metrology", "6"),
    (Export, "export", "Export", "Export", "7"),
    (Save, "save", "Speichern", "Save", "Ctrl+S"),
    (
        SaveAs,
        "save_as",
        "Speichern unter",
        "Save as",
        "Ctrl+Shift+S",
    ),
    (Open, "open", "Projekt öffnen", "Open project", "Ctrl+O"),
    (Fit, "fit", "Auswahl einpassen", "Fit active node", "F"),
    (Reset, "reset", "Kamera zurücksetzen", "Reset camera", "R"),
    (Follow, "follow", "Scanner folgen", "Follow scanner", "C"),
    (Grid, "grid", "Raster", "Grid", "G"),
    (Hud, "hud", "Rechte Seitenleiste", "Right sidebar", "H"),
    (Console, "console", "Konsole", "Console", "Backtick"),
    (
        Cancel,
        "cancel",
        "Werkzeug abbrechen",
        "Cancel tool",
        "Escape",
    ),
    (
        Delete,
        "delete",
        "Punkte löschen",
        "Delete points",
        "Delete",
    ),
    (
        DeleteAlt,
        "delete_alt",
        "Löschen (alternativ)",
        "Delete (alternate)",
        "Backspace",
    ),
    (Undo, "undo", "Rückgängig", "Undo", "Ctrl+Z"),
    (Redo, "redo", "Wiederholen", "Redo", "Ctrl+Shift+Z"),
    (
        RedoAlt,
        "redo_alt",
        "Wiederholen (alternativ)",
        "Redo (alternate)",
        "Ctrl+Y",
    ),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Chord {
    key: Key,
    ctrl: bool,
    alt: bool,
    shift: bool,
}

impl Chord {
    fn bindable(key: Key) -> bool {
        !matches!(
            key,
            Key::ShiftLeft
                | Key::ShiftRight
                | Key::ControlLeft
                | Key::ControlRight
                | Key::AltLeft
                | Key::AltRight
                | Key::SuperLeft
                | Key::SuperRight
        )
    }

    fn from_event(event: &egui::Event) -> Option<Self> {
        let egui::Event::Key {
            key,
            modifiers,
            pressed: true,
            repeat: false,
            ..
        } = *event
        else {
            return None;
        };
        Self::bindable(key).then_some(Self {
            key,
            ctrl: modifiers.ctrl || modifiers.command,
            alt: modifiers.alt,
            shift: modifiers.shift,
        })
    }

    fn parse(value: &str) -> Option<Self> {
        let mut parts = value.rsplit('+');
        let key = Key::from_name(parts.next()?)?;
        let mut chord = Self {
            key,
            ctrl: false,
            alt: false,
            shift: false,
        };
        for part in parts {
            match part {
                "Ctrl" => chord.ctrl = true,
                "Shift" => chord.shift = true,
                "Alt" => chord.alt = true,
                _ => return None,
            }
        }
        Self::bindable(key).then_some(chord)
    }

    fn label(self) -> String {
        let mut name = String::new();
        if self.ctrl {
            name.push_str("Ctrl+");
        }
        if self.alt {
            name.push_str("Alt+");
        }
        if self.shift {
            name.push_str("Shift+");
        }
        name.push_str(self.key.name());
        name
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Controls {
    navigation: Navigation,
    bindings: [Option<Chord>; ACTIONS.len()],
}

impl Default for Controls {
    fn default() -> Self {
        Self {
            navigation: Navigation::default(),
            bindings: std::array::from_fn(|i| Chord::parse(ACTIONS[i].4)),
        }
    }
}

impl Controls {
    pub(crate) fn parse(text: &str) -> Self {
        let mut c = Self::default();
        let mut orthographic = false;
        for (key, value) in text.lines().filter_map(|line| line.split_once('=')) {
            let value = value.trim();
            if key.trim() == "navigation" {
                c.navigation = Navigation::parse(value).unwrap_or_default();
            } else if key.trim() == "projection" {
                orthographic = value == "orthographic";
            } else if let Some(id) = key.trim().strip_prefix("hotkey.")
                && let Some(i) = ACTIONS.iter().position(|a| a.1 == id)
            {
                if value == "none" {
                    c.bindings[i] = None;
                } else if let Some(chord) = Chord::parse(value) {
                    c.bindings[i] = Some(chord);
                }
            }
        }
        c.navigation.orthographic = orthographic;
        // Validate the completed map, not intermediate states during a swap.
        if c.bindings
            .iter()
            .enumerate()
            .any(|(i, b)| b.is_some_and(|k| c.conflict(i, k).is_some()))
        {
            c.bindings = Self::default().bindings;
        }
        c
    }

    fn conflict(&self, index: usize, chord: Chord) -> Option<(&'static str, &'static str)> {
        // Settings consumes Command+Comma even with additional Shift/Alt.
        if chord.ctrl && chord.key == Key::Comma {
            return Some(("Einstellungen", "Settings"));
        }
        self.bindings
            .iter()
            .enumerate()
            .find(|(i, b)| *i != index && **b == Some(chord))
            .map(|(i, _)| (ACTIONS[i].2, ACTIONS[i].3))
    }

    pub(crate) fn serialize(&self) -> String {
        use std::fmt::Write;
        let button = |b| BUTTONS.iter().find(|item| item.0 == b).unwrap().1;
        let n = self.navigation;
        let mut text = format!(
            "navigation={},{},{}\n",
            button(n.orbit),
            button(n.pan),
            n.zoom
        );
        text.push_str(if n.orthographic { "projection=orthographic\n" } else { "projection=perspective\n" });
        for (a, binding) in ACTIONS.iter().zip(self.bindings) {
            let name = binding.map_or_else(|| "none".to_owned(), Chord::label);
            writeln!(text, "hotkey.{}={name}", a.1).unwrap();
        }
        text
    }

    pub(crate) fn action(&self, event: &egui::Event) -> Option<Action> {
        let chord = Chord::from_event(event)?;
        self.bindings
            .iter()
            .position(|b| *b == Some(chord))
            .map(|i| ACTIONS[i].0)
    }
}

fn applied(ctx: &egui::Context) -> Controls {
    ctx.data(|d| d.get_temp(egui::Id::unique("viewport-controls")))
        .unwrap_or_default()
}

pub(crate) fn hint(ctx: &egui::Context, label: &str, actions: &[Action]) -> String {
    let keys = ACTIONS
        .iter()
        .zip(applied(ctx).bindings)
        .filter(|(a, _)| actions.contains(&a.0))
        .filter_map(|(_, b)| b.map(Chord::label))
        .collect::<Vec<_>>();
    if keys.is_empty() {
        label.to_owned()
    } else {
        format!("{label} ({})", keys.join(" / "))
    }
}

pub fn apply(ctx: &egui::Context, c: &Controls) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::unique("viewport-controls"), c.clone()));
}
impl Navigation {
    pub(crate) fn current(ctx: &egui::Context, reserve_left: bool) -> Self {
        let mut n = applied(ctx).navigation;
        if reserve_left {
            let spare = if [n.orbit, n.pan].contains(&Button::Middle) {
                Button::Secondary
            } else {
                Button::Middle
            };
            if n.orbit == Button::Primary {
                n.orbit = spare;
            }
            if n.pan == Button::Primary {
                n.pan = spare;
            }
        }
        n
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn applied_gestures_keep_primary_available_during_selection() {
        let ctx = egui::Context::default();
        let c = Controls::parse("navigation=left,right,-1.5");
        apply(&ctx, &c);
        assert_eq!(Navigation::current(&ctx, false), c.navigation);
        let reserved = Navigation::current(&ctx, true);
        assert_eq!(reserved.orbit, Button::Middle);
        assert_eq!(reserved.pan, Button::Secondary);
        assert_eq!(reserved.zoom, -1.5);
        apply(&ctx, &Controls::parse("navigation=middle,left,2"));
        assert_eq!(Navigation::current(&ctx, true).pan, Button::Secondary);
        for bad in [
            "left,left,1",
            "middle,right,NaN",
            "left,right,0",
            "invalid,right,1",
        ] {
            assert_eq!(Navigation::parse(bad), None);
        }
    }

    #[test]
    fn viewport_hints_show_only_applied_shortcuts() {
        let ctx = egui::Context::default();
        apply(
            &ctx,
            &Controls::parse("hotkey.redo=Alt+F\nhotkey.redo_alt=none\nhotkey.grid=none"),
        );
        assert_eq!(hint(&ctx, "Redo", &[Redo, RedoAlt]), "Redo (Alt+F)");
        assert_eq!(hint(&ctx, "Grid", &[Grid]), "Grid");
    }

    #[test]
    fn shortcut_popup_rejects_conflict_and_accepts_replacement() {
        use egui::{Context, Event, Modifiers, RawInput, Shape};
        let ctx = Context::default();
        let mut c = Controls::default();
        let mut frame = |events| {
            let mut output = ctx.run_ui(
                RawInput {
                    events,
                    ..Default::default()
                },
                |ui| hotkeys(ui, &mut c, false),
            );
            output.textures_delta.clear();
            output
        };
        frame(vec![]);
        let shapes = frame(vec![]).shapes;
        let pos = shapes
            .iter()
            .find_map(|s| match &s.shape {
                Shape::Text(t) if t.galley.text() == "F" => Some(t.visual_bounding_rect().center()),
                _ => None,
            })
            .unwrap();
        let click = |pressed| Event::PointerButton {
            pos,
            button: Button::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        frame(vec![Event::PointerMoved(pos), click(true)]);
        frame(vec![click(false)]);
        let press = |key| Event::Key {
            key,
            modifiers: Modifiers::NONE,
            pressed: true,
            repeat: false,
            physical_key: Some(key),
        };
        frame(vec![press(Key::R)]);
        let warning = frame(vec![]).shapes;
        assert!(
            warning
                .iter()
                .any(|s| matches!(&s.shape, Shape::Text(t) if t.galley.text().contains("In use")))
        );
        frame(vec![press(Key::J)]);
        assert_eq!(c.action(&press(Key::J)), Some(Fit));
        assert_eq!(c.action(&press(Key::R)), Some(Reset));
    }

    #[test]
    fn projection_click_changes_draft_and_survives_apply() {
        let ctx = egui::Context::default();
        let mut c = Controls::default();
        let mut frame = |events| {
            ctx.run_ui(egui::RawInput {events, ..Default::default()}, |ui| navigation(ui, &mut c, true))
        };
        let mut out = frame(vec![]);
        out.textures_delta.clear();
        let pos = out.shapes.iter().find_map(|s| match &s.shape {
            egui::Shape::Text(t) if t.galley.text() == "Orthogonal" => Some(t.visual_bounding_rect().center()),
            _ => None,
        }).unwrap();
        for pressed in [true,false] {
            frame(vec![egui::Event::PointerMoved(pos),egui::Event::PointerButton {
                pos, button: Button::Primary, pressed, modifiers: Default::default(),
            }]).textures_delta.clear();
        }
        assert!(!Navigation::current(&ctx,false).orthographic);
        assert!(c.navigation.orthographic);
        apply(&ctx,&Controls::parse(&c.serialize()));
        assert!(Navigation::current(&ctx,true).orthographic);
    }

    #[test]
    fn pages_render_in_both_languages_without_changing_draft() {
        let ctx = egui::Context::default();
        let mut c = Controls::parse("navigation=left,right,-1.5\nhotkey.fit=Alt+F");
        let initial = c.clone();
        for de in [true, false] {
            ctx.run_ui(Default::default(), |ui| {
                navigation(ui, &mut c, de);
                hotkeys(ui, &mut c, de);
            }).textures_delta.clear();
        }
        assert_eq!(initial, c);
    }

    #[test]
    fn recording_skips_modifier_presses_before_the_key() {
        let press = |key| egui::Event::Key {
            key,
            modifiers: egui::Modifiers::CTRL,
            repeat: false,
            pressed: true,
            physical_key: Some(key),
        };
        let events = [press(Key::ControlLeft), press(Key::F)];
        assert_eq!(
            events.iter().find_map(Chord::from_event),
            Chord::parse("Ctrl+F")
        );
    }

    #[test]
    fn dispatch_matches_event_modifiers_exactly_and_ignores_repeats() {
        let c = Controls::parse("hotkey.fit=Ctrl+G");
        let event = |key, modifiers, repeat| egui::Event::Key {
            key,
            modifiers,
            repeat,
            pressed: true,
            physical_key: None,
        };
        use egui::Modifiers as M;
        assert_eq!(c.action(&event(Key::G, M::NONE, false)), Some(Grid));
        assert_eq!(c.action(&event(Key::G, M::CTRL, false)), Some(Fit));
        assert_eq!(c.action(&event(Key::G, M::COMMAND, false)), Some(Fit));
        assert_eq!(c.action(&event(Key::G, M::CTRL, true)), None);
        assert_eq!(c.action(&event(Key::F, M::NONE, false)), None);
        assert_eq!(
            c.action(&event(Key::Z, M::COMMAND | M::SHIFT, false)),
            Some(Redo)
        );
        assert_eq!(
            c.action(&event(Key::S, M::COMMAND | M::SHIFT, false)),
            Some(SaveAs)
        );
        assert_eq!(c.action(&event(Key::C, M::COMMAND, false)), None);
    }

    #[test]
    fn reject_conflicts_but_allow_swaps_and_unbinding() {
        let defaults = Controls::default();
        assert!(defaults.bindings.iter().all(Option::is_some));
        for invalid in [
            "hotkey.fit=R",
            "hotkey.fit=Ctrl+Shift+Comma",
            "hotkey.fit=Ctrl+Comma",
            "hotkey.fit=Ctrl+Z",
        ] {
            assert_eq!(Controls::parse(invalid), defaults, "{invalid}");
        }
        let swapped = Controls::parse("hotkey.fit=R\nhotkey.reset=F\nhotkey.delete_alt=none");
        assert_ne!(swapped, defaults);
        assert_eq!(Controls::parse(&swapped.serialize()), swapped);
        assert!(swapped.serialize().contains("hotkey.fit=R\n"));
    }
}
