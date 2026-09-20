# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

GRL ROV Simulator — a Godot 4.3 (Mobile renderer) GDScript project simulating a tethered underwater ROV: 6DOF thruster-based flight physics, dual-stick gamepad + keyboard control, multiple camera views, a HUD instrument cluster, and a data-driven "structure" task system (valves/bolts to inspect/toggle). Single scene (`res://scenes/main.tscn`); GDScript is interpreted directly by the engine, so there is no build step.

## Current focus (2026-09-20) — tether work is PAUSED

**The tether / via-point routing investigation is PAUSED, not abandoned.** Do not
start new tether analysis, routing changes or CSV column work unless a task asks
for it by name.

- Its complete record is `TETHER_INVESTIGATION_LOG.md` at the repo root; start at
  the **CLOSEOUT** entry (2026-09-20), which is self-contained.
- The leg-trace CSV schema is **frozen at 161 columns**. The eight `rope_*`
  columns (154-161, Stage 25) are **REFUTED as a zigzag detector but KEPT
  deliberately — do not revert them**, and do not revert the Stage 25 section of
  `LEG_TRACE_TRACKER_SPEC.md`.
- `HANDOVER.md` at the repo root is the standalone brief for a fresh session.

**Next focus is game-world build work:** subsea structures, the seabed and sea
environment, fault diagnostics and troubleshooting, plus an ROV model to be
imported. Details for that work are **not yet specified** — do not design for it
in advance; wait for the task.


## Repo layout — ONE repository, read this before any git command

There is **exactly one git repository**, and its root is
`C:\ROV SIMULATOR WITH ADVANCED TRACKER`. The only `.git` directory in the tree
lives there.

```
C:\ROV SIMULATOR WITH ADVANCED TRACKER\      <-- REPO ROOT (the only .git)
├─ TETHER_INVESTIGATION_LOG.md               <-- at ROOT, not in the Godot folder
├─ LEG_TRACE_TRACKER_SPEC.md                 <-- at ROOT
├─ HANDOVER.md                               <-- at ROOT
├─ .gitignore
├─ launch.bat                                <-- UNTRACKED, never commit, never edit
├─ live_flight_*.csv                         <-- UNTRACKED, never commit
├─ gamepad_diagnostics\                      <-- standalone Python, not Godot
└─ GODOT_PROJECT\
   └─ grl-rov-simulator\                     <-- PLAIN SUBFOLDER. Not a submodule,
      ├─ CLAUDE.md                               not a nested repo, not a worktree.
      ├─ project.godot                           The Godot project root.
      └─ scripts\  scenes\  shaders\  addons\
```

`GODOT_PROJECT\grl-rov-simulator` is a **plain subfolder of this one repo**.
Run every `git` command from the repo root and write pathspecs relative to it
(`GODOT_PROJECT/grl-rov-simulator/scripts/tms.gd`, not `scripts/tms.gd`).

Two markdown files that sessions repeatedly look for in the wrong place:
**`TETHER_INVESTIGATION_LOG.md` and `LEG_TRACE_TRACKER_SPEC.md` are at the REPO
ROOT**, not under `GODOT_PROJECT\grl-rov-simulator\`. If a task names the Godot
path for either, the task is wrong — use the real path and say so in the report.
Do not create a duplicate at the other location.

The `old-local-origin` remote points at `C:/ROV_SIMULATOR-taut-route-solver`,
which **no longer exists on disk** (it was a worktree, removed after its own main
repo was renamed). It is dead. Do not fetch, push or try to repair it.

## Commit discipline — explicit pathspec, always

- **Stage file by file with an explicit pathspec: `git add "<exact path>"`.**
- **NEVER `git add -A`, `git add .`, `git add -u`, or a bare `git commit`.**
  Untracked flight CSVs in this repo run to hundreds of megabytes each; a single
  `git add -A` commits ~1.8 GB of them irreversibly into history.
- **NEVER commit any of these, under any circumstance:**
  - `launch.bat` — also **never edit it**, and never add `--tether-debug` to it
  - `live_flight_*.csv` (including `live_flight_stage13_full.csv`)
  - `.claude_output.txt`
  - anything under `GODOT_PROJECT\grl-rov-simulator\assets\rov_model\`
  - `%TEMP%` scratch (`%TEMP%\kink_audit\`, `%TEMP%\reelin_audit\`, and the
    session scratchpad) — outside the repo; keep analysis intermediates there
- The root `.gitignore` covers `.claude_output.txt` (line 8), `launch.bat`
  (line 9) and `live_flight_*.csv` (line 10). The last two were added
  2026-09-20 in commit `5f21b80`; until then they were held out by this
  pathspec discipline alone. **The ignore file does not replace the
  discipline** — `git add -A` would still stage anything newly generated that
  no pattern happens to match. Treat all three as permanently untracked.
- Group commits sensibly (docs in one, code in another) and report every commit
  message with its resulting SHA.

## Commands

- GUI editor: `"C:/GEMINI ROV SIMULATOR/GODOT/Godot_v4.3-stable_win64.exe"` (also the real-flight launcher — see `launch.bat` in the tracker root, which invokes this same exe with `--leg-trace --leg-trace-csv=...`)
- Headless console executable (CLI runs, smoke tests): `"C:/GEMINI ROV SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe"`
- Headless smoke test from this directory (loads the main scene, runs one pass, exits — catches parse/script errors): `"C:/GEMINI ROV SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . --quit`
- Automated visual verification via the `DebugScreenshot` autoload (`scripts/_debug_screenshot.gd`): waits a given frame count for the scene to settle, saves the viewport as a PNG, then quits — useful for confirming HUD layout changes without opening the editor:
  `"C:/GEMINI ROV SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --screenshot=out.png --quit-after=30`
- Tether/winch recovery verification via the `DebugTetherTest` autoload (`scripts/_debug_tether_test.gd`): undocks the ROV, places it at a given offset from the TMS anchor with a given amount of tether slack, holds reel-in with zero manual thrust, and logs distance/tether_length_meters/velocity every 2 simulated seconds until it docks or times out — a total no-op unless `--tether-test` is passed:
  `"C:/GEMINI ROV SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --tether-test --tether-test-offset=60,-8,25 --tether-test-slack=100 --tether-test-max-sec=60`
  - `--tether-test-manual-fly`: flies the ROV toward the anchor under plain thrust with neither `tether_pay_out` nor `tether_reel_in` ever pressed, and fails loudly if `tether_length_meters` moves at all — proves flying closer alone can't shrink it.
  - `--tether-test-debounce`: freezes the ROV with slack, then fires a single 1-physics-frame reel-in blip (must NOT move `tether_length_meters`) followed by a genuine sustained hold (must reel in normally) — proves `rov_controller.gd`'s `TETHER_INPUT_DEBOUNCE_FRAMES` filters spurious input blips without hurting real responsiveness. Prints `RESULT=PASS`/`FAIL`.
  - `--tether-test-pay-out-cap`: starts near the 300m `TETHER_MAX_METERS` ceiling and holds pay-out past it, failing if `tether_length_meters` ever exceeds 300 or doesn't land exactly on it. Prints `RESULT=PASS`/`FAIL`.
  - `--tether-test-current=strength,degrees`: applies a water current for the whole test (same convention as `--rope-test-current` below) — combine with the default winch-recovery mode to verify dead-stick recovery still completes with current pushing directly against the winch.
  - `--tether-debug` (any tether-test mode, or a normal play session): makes `rov_controller.gd` (and `structure_selector.gd`'s menu-warp handler) print a `[TETHER_DEBUG]` line every time `tether_length_meters` actually changes — which cause (PAY_OUT/REEL_IN/DOCK/UNDOCK/STRUCTURE_WARP), the raw pre-debounce input state where applicable, and the physics frame/timestamp. Silent when nothing changes, so a clean run produces zero output.
- Tether visual/rope-sag verification via the `DebugRopeTest` autoload (`scripts/_debug_rope_test.gd`): freezes the ROV at a given offset from the TMS with a given amount of slack and water current, then logs the tether rope simulation's max sag depth, max current-aligned lateral deviation, chain length vs. target, and frame-to-frame point movement (the jitter signal) every simulated second — a total no-op unless `--rope-test` is passed:
  `"C:/GEMINI ROV SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --rope-test --rope-test-offset=25,-2,0 --rope-test-slack=10 --rope-test-current=3,0 --rope-test-duration=20`
  - `--rope-test-current-flip-interval=N`: flips `current_direction_degrees` by 180° every N seconds — proves an abrupt current reversal can't destabilize the rope (checks max frame-to-frame point jitter across the whole run).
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

### Annotated safety tag BEFORE any risky change (mandatory, no exceptions)

**Protected functions: `_find_via_points` and `_first_crossing_in_segment` in
`GODOT_PROJECT/grl-rov-simulator/scripts/tms.gd`.**

Any risky change — and **ALWAYS** any change touching `_find_via_points` or
`_first_crossing_in_segment` in `scripts/tms.gd` — must begin by creating an
**annotated** git safety tag, **before any edit is made**. No edit before the tag
exists. Creating it afterwards does not satisfy this rule; the point is that the
tag records the last-known-good HEAD, which is only true if it is cut first.

```
git tag -a <tag-name> -m "<what is about to be attempted and why>"
```

The task report must then state, explicitly:

1. the exact tag name,
2. the HEAD SHA the tag points at, and
3. the literal revert command, ready to paste
   (e.g. `git reset --hard <tag-name>`).

History (2026-08-19): the previous rule was a blanket no-touch on
`_find_via_points` and `_first_crossing_in_segment`. That blanket rule is
**LIFTED** — both functions may now be modified when a fix genuinely requires it.
This safety-tag rule replaces it. Note that lifting the blanket ban did **not**
make modification standing-granted: **authorization is still required per task
and by name.** If a task appears to require touching either function without that
task having named it, stop and ask rather than proceeding.

### Clipboard auto-copy + Notepad auto-open

At the end of every response where you report findings, diagnoses, root-cause explanations, diffs, or summaries, always do BOTH of the following automatically, every time, without being asked:

1. Copy that full text to the Windows clipboard using PowerShell's `Set-Clipboard` (or `clip.exe`, more reliable in this environment), so it can be pasted directly into another chat window without manual copying. If a response is very long, copy the full text — do not truncate what gets copied to the clipboard.
2. ALSO write the same full text to `C:\ROV SIMULATOR WITH ADVANCED TRACKER\.claude_output.txt` (already gitignored — never let this file get committed) and open it with `Start-Process notepad.exe -ArgumentList 'C:\ROV SIMULATOR WITH ADVANCED TRACKER\.claude_output.txt'`. This is a non-blocking, fire-and-forget open — do not wait on it, do not prompt for confirmation first. This exists because Snyman runs multiple AI tools at once and repeatedly loses clipboard contents to contention between them; the Notepad window popping up on the taskbar is the actual notification he relies on, the clipboard copy alone is not sufficient. (Path updated 2026-08-09 — the previous target, `C:\ROV_SIMULATOR-taut-route-solver`, was a worktree removed after its own main repo was renamed elsewhere; this repo root is the confirmed primary location going forward.)

Both steps are required on every report, not just one or the other.

### Reporting protocol (standing instruction — follow after EVERY task, no exceptions)

After finishing any task assigned in this repo, before saying you're done:

1. Run and capture:
   - `git status --short`
   - `git log --oneline -5`
   - `git show --stat HEAD` (and `HEAD~1`, `HEAD~2`, ... for each commit made this task)
   - `git diff --name-status HEAD~N..HEAD` (N = number of commits made this task)

2. Build a plain-text report in this exact format:

```
=== CLAUDE CODE TASK REPORT ===
Date: <run 'Get-Date'>
Task assigned: <one-line echo of what was asked>

--- Actions taken ---
<bullet list, plain sentences, what you actually did>

--- Files changed/committed ---
<full file list with status (M/A/D), from git diff --name-status>

--- Commits made this task ---
<hash + full message, one block per commit>

--- Git status after ---
<output of git status --short — flag if NOT clean>

--- Tests / checks run ---
<any regression/diagnostic output, pass/fail>

--- Issues, deviations, or open questions ---
<anything that didn't go as instructed, anything you need a decision on>
=== END REPORT ===
```

3. Copy the ENTIRE report to clipboard — nothing else in the clipboard, no extra commentary before/after: `$report | Set-Clipboard` (or pipe through `clip.exe` if `Set-Clipboard` is unreliable that session).

4. ALSO write the same report to `C:\ROV SIMULATOR WITH ADVANCED TRACKER\.claude_output.txt` and open it in Notepad: `$report | Out-File -FilePath 'C:\ROV SIMULATOR WITH ADVANCED TRACKER\.claude_output.txt' -Encoding utf8` then `Start-Process notepad.exe -ArgumentList 'C:\ROV SIMULATOR WITH ADVANCED TRACKER\.claude_output.txt'`. Non-blocking — do not wait for it, do not ask for confirmation first. Both this and step 3 are required every time, not either/or — see "Clipboard auto-copy + Notepad auto-open" above for why.

5. Tell Snyman in the terminal: "Report copied to clipboard and opened in Notepad — paste into the Claude chat."
