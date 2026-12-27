# Open3DScan UI framework

Start with the [visual contract](ui-design-guidelines.md). The framework lives in `crates/scan-app/src`; there is no runtime plugin loader. Registry entries are compiled into the binary. Prefer exhaustive Rust matches to string-based callbacks.

| Change | Read first | Code owner |
| --- | --- | --- |
| Add a mode, add restrictions or move navigation | [Workspace contracts](ui-workspaces.md) | `app.rs`, `panels/mod.rs`, `app/ribbon.rs` |
| Add a command, variant or route | [Tool registry](ui-tool-registry.md) | `app/ribbon/catalog.rs`, `actions.rs` |
| Build a form | [Components](ui-components.md) | `ui_kit`, `panels`, `app/ribbon/inspector.rs` |
| Change input, confirmation or state transitions | [Interactions](ui-interactions.md) | `app.rs`, `interaction`, `viewport` |
| Persist choices | [Profiles and favorites](ui-presets.md) | `preferences.rs`, `app/ribbon/{presets,favorites}.rs` |
| Add visible text | [Localization](ui-localization.md) | Catalog, panel and `settings_nav.rs` |
| Verify a change | [Test matrix](ui-testing.md) | Unit, egui and mock tests |

## Ownership during a frame

1. The shell reads one `AppStateSnapshot` and reconciles the active workspace and operation target. No panel owns its own copy of the scene.
2. The header, search results and pinned tools resolve stable tool IDs. A disabled action is not a request to find another target.
3. `execute_tool` dispatches direct actions, selects a live section, opens the wizard or creates an operation. Hosts own placement, not parameters. Panels validate and emit `UiCommand` through `PanelCtx`.
4. Check command scope at the final send boundary too. Native file dialogs can finish after their initiating control disappears. Poll without requiring the inspector to stay open and revalidate the destination before sending.
5. A successfully queued command is not a completed job. Trust the next snapshot, backend events and explicit errors. Keep diagnostics and operational controls separate.

Do not create a second parameter model for the same tool. Do not have a new UI component open USB devices. The calibration worker is a dedicated existing workflow, not an alternative route to scene acquisition.
