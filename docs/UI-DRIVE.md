# The click-through test

5.1 shipped with crashes on start and while using the interface that no decoder test could see. This test runs the real app and works
it the way a person does: it moves the mouse, clicks and types, through the app's own input queue.

## What it does

| Scenario | What happens |
|---|---|
| `search` | Types into the mode list's search, the Mode Browser (M), the command palette (Ctrl+K) and Modes shown: every letter and digit, every two-letter pair (mode list and browser), punctuation, `%s`, accented, Cyrillic, Chinese and emoji text, over-long text, and every mode's name; picks results with Enter. |
| `modes` | For every mode: searches its name, clicks its row, checks it is selected, presses Start (test signal), opens each tab, presses Stop. |
| `buttons` | Presses the controls of the main screen and what they open (menus, drop-downs, windows), every panel and action of the command palette, types odd text into every text box it meets, then each layout of the new interface with the receiver running. |

Each runs in the `new`, `classic` or `touch` interface. A run starts with a fresh profile and first walks the opening screens to the
end: the setup (every page, then "Skip setup"; the script opens it with `DECT2_SETUP`), the window tour and "Get me listening".
`modes` and `buttons` can be split (`:k/n`). The button crawl is time-boxed (about half an hour a run): when time is up it says so,
leaves the rest of that part out and reports `cut_short=1`.

It fails on a crash, a Rust panic, a crash report, a frame that does not come for 90 s, a mode that cannot be found or selected, or a
search box that does not open. The log (`drive.log`) has one line per step, so the last lines say what was being done.

## Running it

CI: `.github/workflows/ui-drive.yml` (Linux, called from the CI workflow; macOS on tags, nightly and on request) and `release.yml` (the
Windows, macOS and Linux packages themselves). By hand on a built app, on Linux inside `xvfb-run`:

```
tools/ui_drive.sh path/to/dect2 out search:new modes:new:1/4 buttons:classic
```

Settings, data and logs go under the output folder, web requests go to a dead proxy, and file dialogs and links do nothing
(`DECT2_NO_EXTERNAL`). The user's own settings are not touched.

## What it cannot reach

- Anything that needs a radio, a transmitter, a sound input or a real signal: only the built-in test signal is used.
- File dialogs and the things behind them (opening a recording, importing a file), web pages, downloads, updates, uploads, sign-ins.
- Buttons it leaves alone on purpose: quit, restart, install, transmit, delete-all, interface and language switches.
- Dragging and the mouse wheel: tuning by dragging, resizing panels, moving windows. (`--drag-selftest` and `--dockselftest` cover a little.)
- Sliders and number fields are not moved or typed into.
- Windows pulled out onto a second screen, other languages, other display scales (see `ui-shots.yml` for layout).
- Plugins and codecs the user installs; the Android app and the web version.
- It does not judge what is drawn: a wrong or overlapping screen passes.

## The code

`app/ui/ui_drive.cpp`, switched on only by the environment variable `DECT2_UIDRIVE`. It finds widgets through the ImGui hooks of the
screen reader support, and `uidrive::tagMode()` marks which row is which mode: a new mode list needs that one call.
