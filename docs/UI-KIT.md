# OnAir SDR UI kit (app/ui/kit)

A small set of components on top of Dear ImGui (ImGui stays). One theme file, one set of components, so a layout fix lands everywhere.

## Rules
1. No raw `ImGui::SameLine` chains for toolbars: use `kit::beginFlow` / `kit::flowItem(width)` so items wrap and are never clipped.
2. No literal colours or pixel sizes in panels: read `kit::tokens()` (colour roles bg0..bg3, border, text, textDim, accent, ok, warn, error, selection, hover; spacing s2..s16; rowH, controlH, headerH) and scale with `kit::px()`.
3. The presets (Classic, Dev A (default since 3.2), Dev B) fill the colour roles in `ui2_theme.cpp` (`kit::syncTokens()` follows `ui2::T`). Panels never pick a preset.
4. Accent means selected or active, nothing else. ok / warn / error mean status, nothing else.

## Components (kit.h)
| Component | Use |
|---|---|
| `beginTabs` / `tab` / `endTab` / `endTabs` | flat tab strip, selected tab filled |
| `button`, `toggleButton`, `checkbox`, `sw`, `iconButton` | controls; `toggleButton` looks pressed while on |
| `sliderValue`, `combo` | value on the track; combo from an array |
| `panelHeader(title, &open, rightText)` | tool-window header: fold arrow, title, right text, 1 px rule |
| `sectionHeader`, `collapsingSection` | small heading with a rule; collapsible block |
| `beginFlow` / `flowItem(w)` / `endFlow` | wrapping row |
| `beginTable` / `endTable` | thin row separators, `rowH` rows |
| `statusBarBegin` / `statusBarEnd` | bottom bar, 1 px rule on top |
| `tooltip(text, keyHint)` | hover text with a `[key]` hint |
| `meter(frac, width)`, `labelValue` | level bar (ok, warn, error); dim label plus value |
| `levelItem`, `levelBar`, `levelText` with a `LevelSpec` | the level bar with everything it can show (below) |

## Levels
Every level, SNR and S-meter bar is `kit/level.cpp`: a dark track cut into fine segments. It rises at once and falls slower, one bright segment holds the
highest value for a second, the warning and error zones show faintly before they are reached, and the last segment stays red for two seconds after a clip.
`LevelSpec` adds the noise's place on the scale (grey up to it, colour above), a set level (squelch, target), and a scale under the bar. The number stands
beside the bar and is never smoothed. Ask `dialsOn()` first: the user may have chosen analogue dials. Progress bars stay `ImGui::ProgressBar`.

## Movement
`kit/anim.h`. What the mouse or a click moves is short (100 to 160 ms) and always ends: `slide` (a knob, a selection), `state` (a shape that changes),
`colour` (a lamp, a selected fill), `controlCol` (hover and press), `fadeThisWindow` (a view that takes another's place). Dear ImGui's own buttons, lists,
tabs, check marks and tree arrows use the same through the OnAir hooks in `third_party/imgui`. Nothing moves with Reduce motion or in `--shot` runs, and
nothing at rest costs a frame (`tests/app/test_ui_motion.cpp`).

## Converting a file
Run `tools/lint_ui.sh` for the count of raw calls per file, convert one file, run it again. Behaviour must stay identical.
