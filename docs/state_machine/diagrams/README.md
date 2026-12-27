# Excalidraw sources — Go2 RL FSM diagrams (v0.0.6)

Editable Excalidraw-style diagrams for [../README.md](../README.md).  Native
Excalidraw elements (rounded cards, diamonds, multi-point arrows, Excalifont +
pastel colours); PNGs are rendered by the official
[`@excalidraw/cli`](https://github.com/excalidraw/cli), not mermaid/screenshots.

| File | What it shows |
|---|---|
| `go2_rl_fsm_overview.excalidraw` / `.png` | 3-state FSM (PASSIVE / FIXEDDOWN / RL), RL internal `stand_up → locomotion` phases, Action & fall-recovery paths, command fallbacks |
| `go2_rl_standup_entry.excalidraw` / `.png` | StandUp Action route flowchart by current FSM state → RL stand_up → gate → RL locomotion → Action success |
| `go2_rl_standup_action.excalidraw` / `.png` | rqt / Action sequence: click → goal → state-routed entry → stand_up gate → locomotion → result |
| `build_diagrams.py` | stdlib Python scene generator (layout / colours / wording live here) |

## Edit in the browser

Open <https://excalidraw.com/> → **File → Open** (or drag & drop a `.excalidraw`
file).  Cards, labels, arrows and decision diamonds are all native Excalidraw
elements; card text is grouped with its card.  Export PNG with background on
(suggested scale 1.5–2) and overwrite the matching `.png`, or re-render below.
Chinese text falls back to the browser/system sans font because Excalifont has
no CJK glyphs (Latin/digits stay hand-drawn); this is expected.

## Regenerate from the builder

```bash
# writes the three .excalidraw files beside the script (or $DIAGRAM_OUT)
python3 docs/state_machine/diagrams/build_diagrams.py

# render PNG with official Excalidraw CLI 1.4.x (needs Chrome/Chromium/Edge/Firefox)
pnpm dlx @excalidraw/cli@1.4.0 render \
  docs/state_machine/diagrams/go2_rl_fsm_overview.excalidraw \
  --out docs/state_machine/diagrams/go2_rl_fsm_overview.png --scale 1.5
# repeat for go2_rl_standup_entry and go2_rl_standup_action
```

Add `--browser-path "C:\Program Files\Google\Chrome\Application\chrome.exe"`
on Windows when auto-discovery fails.  In this repo the PNGs were rendered on
Windows with Chrome, CLI 1.4.0, scale 1.5 (2688×1648 / 2662×1584 / 2670×1053).

## Conventions (v0.0.6)

- State cards: blue=PASSIVE, amber=FIXEDDOWN; RL container green with violet
  `stand_up` phase and green `locomotion` phase.
- Black solid = command; green = stand_up → locomotion auto handoff; red dashed
  = fall detection / damping recovery.  **No FIXEDSTAND state exists** in the RL
  controller (removed in v0.0.6).
- Full command mapping and conditions live in [../README.md §2–§5](../README.md);
  the overview only draws the key transitions.
- When the FSM changes, update the README tables, this builder's labels/layout,
  the rendered PNGs and the source code/config together.
