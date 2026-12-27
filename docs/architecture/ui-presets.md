# Favorites, presets and scanner profiles

A favorite answers **which command is visible?** A preset answers **which values should populate this form?** Neither is permission to execute a command. Keep both out of scene history.

## Ordered favorites

[The catalog](../../crates/scan-app/src/app/ribbon/catalog.rs) owns each tool. [Pins](../../crates/scan-app/src/app/ribbon/favorites.rs) store ordered keys only. Show global pins first, then pins for the current workspace, without duplicates. Removing a local pin does not remove a global pin. Never make Scan-only controls global or available from Studio or Export.

- The main catalog row activates its tool and closes the menu. The separate `⋯` target opens the row submenu without activating the tool. Reflect pin changes immediately in the star and the strip.
- Keep row actions above the separator and collection actions below. Use the editor to choose scope and reorder. Reset restores the default global Fit, Grid and Undo selection and clears workspace customizations. It does not erase parameter presets.
- Under `$XDG_CONFIG_HOME/creality-raptor-reverse` (fallback `$HOME/.config/creality-raptor-reverse`), `favorites.conf` uses one entry per line. Bare keys are global, including legacy files. A prefixed key such as `Studio:Fit` is local. Preserve order within a scope. An empty file is an intentional empty selection, not first launch. Do not overwrite unreadable or malformed data with defaults.

## Named operation presets

[The preset library](../../crates/scan-app/src/app/ribbon/presets.rs) groups entries by stable tool key in `tool-presets-v1.json`. The first dropdown entry, **Neue Vorlage / New preset**, represents no saved selection. Use `+` to name and save the current parameters. Validate names and reject duplicates within the tool. Selecting an existing entry loads its values; the adjacent red minus requests confirmation before deletion. Cancel leaves the entry intact.

Validate the complete payload before updating any field. Never serialize scene IDs, project bindings, live device state or destination paths as reusable parameters. For example, object export remembers the format, not a filename. Recheck that format against the current object. Loading a preset never opens a save dialog or starts a scan.

When changing the library, lock the stable sidecar, reread the current file under the lock, apply the change and replace the file atomically. A rename alone does not prevent stale writers from losing other instances' additions. Surface errors rather than pretending a save succeeded.

### Validation and compatibility

- For a watertight copy with a floor, base thickness must be at least twice the grid pitch. Invalid drafts cannot be saved, but the dropdown must remain usable. A rejected library entry can be removed only after explicit confirmation.
- Cylinder and plane store `search.multi` and `search.automatic` (0–16). Legacy cylinders without `search` start with one manual pick and no automatic seeds. Never store seed coordinates, target revisions or links to measurement reports. A changed pick mode clears existing seeds.
- Escape belongs to the topmost popup first. Closing the list leaves the inspector and draft intact. Only the next Escape cancels the tool.
- Review of outlier matches is not a preset. Changing the threshold or source revision or closing the tool invalidates that confirmation.

## Different lifetimes

An inspector draft is temporary and tool-specific, even if tools share panel fields. Cancel restores the starting values; a named preset survives reopening. Existing Scan profiles use `ScanPreset` and `PresetStore` in [the Scan preset module](../../crates/scan-app/src/panels/presets.rs). Device settings remain separate. Do not interpret a profile as a workspace snapshot or use it to bypass the [Scan boundary](ui-workspaces.md).
