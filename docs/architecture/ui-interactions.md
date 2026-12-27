# Interaction and cancellation

| Interaction | Example | On activation | On exit |
| --- | --- | --- | --- |
| Immediate | Fit view | Dispatch exactly once, or open the requested utility | No implicit model update |
| Toggle | Grid, shading | Reflect the current view state | Preserve the selected state |
| Operation | Smooth or object export | Open a parameter form, validate before Apply/OK | Cancel restores baseline, never undo an accepted command |
| Live | Exposure | Select the Scan section; explicit changes may be transmitted | Do not pretend to revert hardware by discarding UI state |
| Interactive | Rectangle, base alignment, manual hole selection | Enter a picking mode; a parameterized operation may own that mode | Release picks, overlays and temporary grid |
| Guided | Registration, variants, archive transfer | Use explicit step-specific controls | Close without replaying the last step |
| Wizard | Calibration | Validate identity and readiness before opening a dedicated workflow | Stop its worker, release only the locks owned by this workflow |

Never bubble a click from a chevron, ⋯ button or popup to a parent command. Give modal text entry priority over application shortcuts. Route navigation from keyboard and mouse through the same stage guard. Recheck a held click after a target or history change. Keep non-modal tools pickable in the viewport without interpreting a window drag as a selection.
