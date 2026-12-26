# Excalidraw sources — Go2 RL FSM diagrams

Editable Excalidraw-style diagrams for [../README.md](../README.md).  They use
Excalidraw's native elements (rounded cards, diamonds, multi-point arrows,
Excalifont + pastel colours); the PNGs are rendered by the official
[`@excalidraw/cli`](https://github.com/excalidraw/cli), not screenshots/mermaid.

| File | What it shows |
|---|---|
| `go2_rl_fsm_overview.excalidraw` / `.png` | 4-state FSM, main flow, command fallbacks, auto handoff, fall recovery paths |
| `go2_rl_fall_recovery.excalidraw` / `.png` | Per-tick fall detection → PASSIVE damping → stand_up → auto RL flowchart |
| `go2_rl_stand_macro.excalidraw` / `.png` | rqt one-click stand macro (state-driven protocol) |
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
# repeat for go2_rl_fall_recovery and go2_rl_stand_macro
```

Add `--browser-path "C:\Program Files\Google\Chrome\Application\chrome.exe"`
on Windows when auto-discovery fails.  In this repo the PNGs were rendered on
Windows with Chrome, CLI 1.4.0, scale 1.5 (2634×1644 / 2700×1767 / 2670×1014).

## Conventions

- State cards: blue=PASSIVE, amber=FIXEDDOWN, violet=FIXEDSTAND, green=RL.
- Black solid = manual command; green solid = stand_up auto handoff; red dashed =
  fall detection / damping recovery.
- Full command mapping lives in [../README.md §3](../README.md#3-完整-command--next-状态表);
  the overview only draws the main flow plus key command fallbacks.
- When the FSM changes, update the README tables, this builder's labels/layout,
  the rendered PNGs and the source code/config together.
