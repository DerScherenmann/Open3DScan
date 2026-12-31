# Building a parameter form

Use [the shared field library](../../crates/scan-app/src/ui_kit/fields.rs) for inputs. The panel owns the typed value. The field draws it; it does not dispatch a backend command. A changed value may invalidate a preview. It is not consent to modify geometry.

## Choose a field

| Helper | Use | Contract |
| --- | --- | --- |
| `number` | Exact scalar | Keep the numeric type and domain limits. A suffix displays a unit, not a conversion. |
| `slider` | Bounded adjustment | Reuse the labeled slider. Show the value without requiring a hover. |
| `vector` | Fixed-size related components | Use one axis order throughout input, preview and storage. |
| `range` | Lower and upper bounds | Clamp and order endpoints. Reject invalid persisted inputs before rendering. |
| `toggle` | Independent Boolean | Label the enabled behavior, not the action to invert it. |
| `choice` | Mutually exclusive alternatives | Use radio choices for longer labels. Store the enum, not its translation. |
| `segment` | Short exclusive alternatives | Reserve enough width for both languages. Never communicate state by color alone. |
| `color` | Opaque sRGB | Supply three bytes; do not silently discard alpha from other color models. |
| `object_picker` | Eligible scene objects | Filter candidates first. Match epoch and ID. Never substitute the first object for a missing reference. |
| `file_path` | Editable path | This is text input. The caller validates and handles native dialogs and I/O. |
| `advanced` | Optional settings | Reuse the disclosure card. Keep prerequisites and errors visible when collapsed. |
| `validation` | Inline explanation | Say what is missing and how to fix it. Guard dispatch separately. |

## Assemble the inspector

1. Pick the [interaction type](ui-interactions.md) before choosing a host. Use the same panel code for a docked and floating operation. Keep widget IDs stable across translations and separate across tools.
2. Let the host draw the title, [preset selector](ui-presets.md) and confirmation controls once. Put the required source and most frequently adjusted parameters first. Keep units next to values. Scroll the form, not the workspace header.
3. Keep the target and any preview bound to the initiating project. Recheck before Apply and after asynchronous dialogs. Clear transient overlays on cancellation or invalidation.
4. Live Scan sections are different: the single transport stays above the scrolling Scan content, never in the common shell. Opening a section is not Start. A wizard owns its own step navigation.

See [cleanup](../../crates/scan-app/src/panels/edit/cleanup.rs), [floor removal](../../crates/scan-app/src/panels/edit/floor_removal.rs) and [measurement](../../crates/scan-app/src/panels/metrology.rs) for examples. Range and color are available for future controls. Check the [test matrix](ui-testing.md) before adding another primitive.
