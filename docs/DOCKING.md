# Docking the panels (new interface)

**View > Docking > Use docking** (Ctrl+Alt+D, Cmd+Opt+D on macOS) turns the main window into a dock space. Off by default; not with the
touch interface. Turning it off puts everything back the way it was (floating windows, the usual layout).

With docking on:

- The panels (Modes, Spectrum, List, Analysis, Log) and the tool windows (Map, Memory, Passes ...) are windows you can arrange.
- Drag a window by its title: drop targets appear (a cross on every box, one at each edge of the window). Drop on a side to dock it there, in
  the middle to make it a tab of that box. Drag a title or tab out of its box to float it again.
- The bars between boxes resize them.
- Keyboard (also in View > Docking > Window): Ctrl+Alt+arrows dock the focused window at that edge, Ctrl+Alt+Enter makes it a tab of the
  spectrum, Ctrl+Alt+U undocks it, Ctrl+Alt+PageUp / PageDown switch tabs. On macOS Cmd+Opt instead of Ctrl+Alt.
- The layout is kept per mode. **Save layout as / Load layout / Delete layout** keep named layouts (also from other modes);
  **Reset docked layout** and **Undock all** start again. **View > Reset layout** clears the mode's layout too.

**Windows on another monitor:** the Memory, Frequencies and Map windows have a **Pop out** button that moves them into an operating-system
window of their own (drag it onto any monitor; closing it or **Put back** returns it). Where it was and whether it is out are kept between
runs; a monitor unplugged since brings it back to the first screen. **View > Reset view > Reset layout** puts all of them back into the
main window and forgets their places. Other windows stay inside the OnAir window (make it span both monitors to use the space); more
windows can pop out in later versions. The screen-reader tree covers the main window only; the pop-out windows have their own Dear ImGui
context and are not part of it, so they cannot upset it.

Not possible yet: popping out the dock boxes themselves (Modes, Spectrum, List ...). Tabs cannot be reordered by dragging, and the classic interface does not dock.

Developer check: `--dockselftest` runs a hidden test of dragging, the shortcuts and turning docking off (11 checks).
