# Tool registration checklist

The `tools!` rows in [catalog.rs](../../crates/scan-app/src/app/ribbon/catalog.rs) specify a key, owner, interaction, icon, German/English label and German/English help. The key is serialized; changing it requires migration. `Owner` selects a panel, not the user-facing workspace. Example: smoothing belongs to the mesh panel but also appears in Edit.

1. Add exactly one key. For panel operations choose an existing owner or connect a new owner to the inspector dispatcher. Do not duplicate the large list of IDs in the inspector.
2. Assign an interaction from [the input contract](ui-interactions.md). Bind the action and availability in `actions.rs`. Adding metadata alone does not implement a backend command.
3. Assign the main tile, variant or footer in `groups` or `variants`. Search and favorites use the same key. `Tool::stage()` resolves the first matching workflow, so test shared tools from both categories. A global utility may deliberately have no group. Scan controls are never global utilities.
4. Give each field a stable identity within its tool. Ensure one input event generates at most one mutation. Validate targets again on Apply, since the current scene may have changed.
5. Add DE and EN render tests, command assertions, persistence tests if applicable, and a negative test for unsupported targets. Changing an icon or translation must not invalidate stored settings.

When adding a new workspace update the workspace type, mode menu, stage guard, category list, favorites routing and the test matrix together. Never infer acquisition permissions from a translated title or icon.
