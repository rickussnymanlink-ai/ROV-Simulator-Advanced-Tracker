# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

GRL ROV Simulator — a Godot 4.3 (Mobile renderer) GDScript project simulating a tethered underwater ROV: 6DOF thruster-based flight physics, dual-stick gamepad + keyboard control, multiple camera views, a HUD instrument cluster, and a data-driven "structure" task system (valves/bolts to inspect/toggle). Single scene (`res://scenes/main.tscn`); GDScript is interpreted directly by the engine, so there is no build step.

## Commands

- GUI editor: `C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64.exe`
- Headless console executable (CLI runs, smoke tests): `C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe`
- Headless smoke test from this directory (loads the main scene, runs one pass, exits — catches parse/script errors): `"C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . --quit`
- Automated visual verification via the `DebugScreenshot` autoload (`scripts/_debug_screenshot.gd`): waits a given frame count for the scene to settle, saves the viewport as a PNG, then quits — useful for confirming HUD layout changes without opening the editor:
  `"C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --screenshot=out.png --quit-after=30`
- Tether/winch recovery verification via the `DebugTetherTest` autoload (`scripts/_debug_tether_test.gd`): undocks the ROV, places it at a given offset from the TMS anchor with a given amount of tether slack, holds reel-in with zero manual thrust, and logs distance/tether_length_meters/velocity every 2 simulated seconds until it docks or times out — a total no-op unless `--tether-test` is passed:
  `"C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --tether-test --tether-test-offset=60,-8,25 --tether-test-slack=100 --tether-test-max-sec=60`
- There is no package manager and no automated test suite in this repo. Verify changes by running the project (editor or headless) and, for visual changes, the screenshot flow above.

## Architecture

### Autoloads (singletons — see `project.godot` `[autoload]`)

- `RovState` (`scripts/rov_state.gd`) — single source of truth for ROV telemetry (depth/heading/altitude/pitch/roll/tether) and all hold-mode state (position/depth/heading hold enabled flags + targets). Every other script reads from here rather than tracking its own copy.
- `GamepadCalibration` (`scripts/gamepad_calibration.gd`) — owns gamepad axis mapping. Confirmed raw-axis defaults for this project's controller (left stick X/Y = axes 0/1, right stick X/Y = axes 2/3), with a manual recalibration flow (`recalibrate_gamepad` action) as a fallback for other hardware. Exposes `get_surge()/get_sway()/get_heave()/get_yaw()` — sign-corrected, deadzoned values added on top of keyboard input in `rov_controller.gd`. Movement axes intentionally bypass Godot's InputMap axis bindings for gamepad because this controller has no recognized SDL mapping (`Input.is_joy_known() == false`) and raw axis indices have been observed to shift between sessions.
- `DebugScreenshot` (`scripts/_debug_screenshot.gd`) — headless screenshot capture, see Commands above.

### Movement (`scripts/rov_controller.gd`)

`RigidBody3D`-based 6DOF thruster physics — forces/torques applied in the body's local orientation, not arcade-style world-space flight. Reads keyboard through named InputMap actions (`Input.get_axis` on `move_forward`/`yaw_left`/etc.) and adds gamepad input from `GamepadCalibration` on top, clamped to ±1. Position/Depth/Heading hold are override branches: while the corresponding `RovState` hold flag is on and manual input stays below a small deadzone, a proportional correction force/torque pulls toward the stored target; any real manual input suppresses the correction and continuously drags the target to the ROV's current state, so releasing the stick re-locks wherever the ROV ended up instead of snapping back to the original point.

### HUD speed controls (`scripts/speed_control_panel.gd`)

Sliders bind to `rov_controller.gd`'s exported force/torque properties at runtime via `get()`/`set()` reflection (`_wire_slider`, keyed by property name string). Turn speed is the one exception, wired through `_wire_turn_slider`/`_turn_slider_to_yaw_torque` instead, because its slider range doesn't map 1:1 onto `yaw_torque`'s much smaller physics-sensible range. Every panel slider has `focus_mode = FOCUS_NONE` in the scene — Godot's built-in `ui_left`/`ui_right`/`ui_up`/`ui_down` actions carry default joypad-axis bindings, and a *focused* `Slider` consumes those directly to change its own value, which previously let gamepad stick input silently drag a slider's value around once it had been clicked; disabling focus is the fix, since mouse click-and-drag doesn't require focus.

### Structure/task system

Three scripts form one system and are best read together:

- `scripts/valve_interactable.gd` — generic proximity + facing-angle interactable (distance check plus a dot-product cone, measured from the ROV's own position, not the camera's). Doubles as a valve (OPEN/CLOSED) or a flange-bolt inspection point (INSPECTED/NOT INSPECTED) via configurable state labels; `target_state` lets different structures mix which state counts as "done" per item.
- `scripts/task_manager.gd` — owns the single shared interact prompt/key and task-list UI across whichever structure is active; each frame it picks the closest qualifying valve and routes `interact` to that one only (interactables never handle their own prompt/input, to avoid races across instances sharing one Label/key).
- `scripts/structure_selector.gd` — data-driven structure switcher (`toggle_structure_menu`, key M): parallel exported arrays (one entry per structure) drive which root node is shown, valve auto-discovery (any direct child exposing `can_interact()`), and handing the active structure's valve list to `task_manager.load_valves()`. All structures stay loaded simultaneously; switching just toggles visibility and resets every valve's state on every structure.

### Camera system

`scripts/camera_view_toggle.gd` cycles Chase → Onboard → Remote (`toggle_camera_view`, key C) and toggles `onboard_camera_controller.gd` (mouse-drag pan/tilt pivot, holds position after release) / `remote_camera_controller.gd` (orbit around a fixed focus point, right-drag + scroll to zoom) accordingly. `depth_lighting_controller.gd` darkens fog/ambient/sun with `RovState.depth_meters` and adds an external-view light/fog boost for Chase/Remote, since only Onboard looks down the ROV's own forward-mounted lights. `camera_feed_manager.gd` and `diagnostic_camera_insets.gd` both drive `SubViewport`-hosted `Camera3D`s for picture-in-picture feeds — since a `SubViewport` is not a `Node3D`, both manually copy the vehicle's transform onto each camera every frame rather than relying on scene-tree inheritance.

### `scripts/heading_sphere.gd`

Procedurally drawn (`_draw()`) compass/attitude instrument: heading dial, pitch/roll, and the three hold-status dots are one `Control` so they share consistent scaling/layout math instead of drifting out of alignment when resized independently.

### `scripts/seabed_terrain_generator.gd`

One-time procedural mesh + `HeightMapShape3D` collision built in `_ready()` from a deterministic sine-wave height function (not real noise). A separate flat safety-floor collision shape stays beneath it in the scene as a fallback against collision gaps.

### Debug/diagnostic scripts

Files prefixed `_` (`_debug_screenshot.gd`, `_debug_gamepad_display.gd`) are dev-only tooling, not gameplay. `_debug_gamepad_display.gd` is a pure raw-input logger (reads `Input.get_joy_axis`/`is_joy_button_pressed` directly and touches no InputMap action) used to diagnose real axis/button indices on new controller hardware — safe to leave attached since it cannot affect gameplay. A standalone (non-Godot) Python diagnostic, `gamepad_diagnostics/axis_calibration_test.py`, lives two levels up from this project (at the repo root) and was used to independently confirm the controller axis mapping now hardcoded in `GamepadCalibration`.

## Standing instructions

### Clipboard auto-copy

At the end of every response where you report findings, diagnoses, root-cause explanations, diffs, or summaries, always copy that full text to the Windows clipboard using PowerShell's `Set-Clipboard` (or `clip.exe`), so it can be pasted directly into another chat window without manual copying. Do this automatically, every time, without being asked. If a response is very long, copy the full text — do not truncate what gets copied to the clipboard.
