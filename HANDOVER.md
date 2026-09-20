# HANDOVER — GRL ROV Simulator (Advanced Tracker clone)

Standalone brief for a session with no prior context. Everything needed to start
work is here or pointed at from here. Written 2026-09-20 at the close of the
tether investigation.

---

## 1. Where you are

| | |
|---|---|
| Repo root | `C:\ROV SIMULATOR WITH ADVANCED TRACKER` |
| Branch | `tether-taut-route-solver` |
| HEAD at handover | `ccb84aa` — `log: withdraw 0.466 clearance recommendation; shell-mode duration re-test` (the docs commits from this handover sit on top of it) |
| Main branch | `main` (exists only on the dead `old-local-origin` remote; not checked out locally) |
| Engine | Godot **4.3 stable**, **Mobile** renderer, GDScript. No build step — the engine interprets the scripts directly. |
| Project name | `*** EXPERIMENTAL CLONE - ADVANCED TRACKER *** GRL ROV Simulator` |

**There is exactly ONE git repository.** Its `.git` is at the repo root above and
it is the only one in the tree. `GODOT_PROJECT\grl-rov-simulator` is a **plain
subfolder** — not a submodule, not a nested repo, not a worktree. Run git from
the repo root and write pathspecs relative to it.

---

## 2. Key paths

```
C:\ROV SIMULATOR WITH ADVANCED TRACKER\        <-- REPO ROOT
├─ HANDOVER.md                                 <-- this file
├─ TETHER_INVESTIGATION_LOG.md                 <-- 7,100+ lines, the paused work
├─ LEG_TRACE_TRACKER_SPEC.md                   <-- CSV schema spec, Stages 1-25
├─ PLATE_TIEBREAK_HYSTERESIS_DESIGN.md
├─ POST_EDGE_CONSISTENCY_DESIGN.md
├─ SESSION_HANDOFF_2026-08-09.md               <-- older handoff, superseded by this
├─ .gitignore
├─ launch.bat                                  <-- UNTRACKED. Never commit. Never edit.
├─ live_flight_*.csv                           <-- UNTRACKED, 23 files, ~1.8 GB total
├─ .claude_output.txt                          <-- gitignored report drop
├─ gamepad_diagnostics\axis_calibration_test.py <-- standalone Python, not Godot
└─ GODOT_PROJECT\grl-rov-simulator\            <-- the Godot project root
   ├─ CLAUDE.md                                <-- standing instructions. READ IT.
   ├─ project.godot
   ├─ scenes\main.tscn                         <-- the ONLY scene
   ├─ scripts\                                 <-- 32 .gd files; `_`-prefixed are dev tools
   ├─ shaders\grayscale.gdshader
   └─ addons\verlet_rope_4_gd\
```

**The two big markdown files live at the REPO ROOT**, not inside the Godot
folder. Tasks sometimes name the Godot path for them; that path does not exist.
Use the real one and say so. Do not create a duplicate.

Godot executables (outside this repo):
- GUI editor / real-flight launcher: `C:\GEMINI ROV SIMULATOR\GODOT\Godot_v4.3-stable_win64.exe`
- Headless console: `C:\GEMINI ROV SIMULATOR\GODOT\Godot_v4.3-stable_win64_console.exe`
- Headless smoke test (catches parse/script errors):
  `"...Godot_v4.3-stable_win64_console.exe" --headless --path . --quit`

---

## 3. What works today

Running and verified in the current build:

- **Flight physics** — `RigidBody3D` 6DOF thruster model, forces/torques applied
  in the body's local frame (not arcade world-space). Dual-stick gamepad plus
  keyboard.
- **Hold modes** — position / depth / heading hold, as override branches that
  yield to any real manual input and re-lock wherever the ROV ends up.
- **Gamepad calibration** (`GamepadCalibration` autoload) — raw-axis mapping with
  a manual recalibration flow; deliberately bypasses Godot's InputMap axis
  bindings because this controller has no SDL mapping and its raw axis indices
  have been observed to shift between sessions.
- **Cameras** — Chase / Onboard / Remote cycle (key `C`), plus SubViewport
  picture-in-picture feeds and depth-driven fog/ambient/sun dimming.
- **HUD** — procedurally drawn heading/attitude sphere, telemetry cluster, speed
  control panel wired to the controller's exported properties by reflection.
- **Structure/task system** — data-driven structure switcher (key `M`) over 15
  subsea structures already present in `main.tscn` (Manifold, Jacket, Wellhead,
  XmasTree, PLEM, PLET, SDU, SSIV, UTA, Template, TieIn, TreeCap, RiserBase,
  Mudmat, Jumper), with proximity + facing-cone valve/bolt interactables and a
  shared prompt/task list.
- **Seabed** — one-time procedural mesh plus `HeightMapShape3D` collision built
  from a deterministic sine height function (not noise), with a flat safety-floor
  collider beneath it as a gap fallback.
- **Tether** — TMS winch with pay-out / reel-in, a 300 m `TETHER_MAX_METERS`
  ceiling, a Verlet rope simulation (27 points for the whole tether at any
  length), via-point routing around structure members, and two parallel routers
  (`DEFAULT` and `NEW_SOLVER`) logged side by side.
- **Leg-trace instrumentation** — a **161-column** CSV written per router per leg
  per frame when `--leg-trace` is active, with an F9 runtime toggle.
- **Headless debug harnesses**, all no-ops unless their flag is passed:
  `--tether-test` (winch recovery, plus `-manual-fly`, `-debounce`,
  `-pay-out-cap`, `-current`), `--rope-test` (rope sag/jitter, plus
  `-current-flip-interval`), `--screenshot=` (visual verification), and the
  synthetic taut-solver / OBB / geometry-audit tests.

**There is no package manager and no automated test suite.** Verify changes by
running the project (editor or headless) and, for visual changes, the screenshot
flow.

---

## 4. What is paused, and where its record lives

**The tether / via-point routing investigation is PAUSED — not abandoned, and
nothing in it is retracted by pausing.**

Its complete record is **`TETHER_INVESTIGATION_LOG.md`** at the repo root. Start
at the **`## CLOSEOUT — tether investigation PAUSED (2026-09-20)`** entry at the
end; it is written to be self-contained, so you do not need to read the other
6,900 lines to restart. In one paragraph:

Three separable visual failures were isolated — **FOLD** (the router places a
genuinely folded route; visible in the CSV; cleared by reeling in), **FLICKER**
(the router hops between multiple valid routes with `converged` True throughout;
visible as discrete hopping; cleared by paying out past slack ratio ~14), and
**ZIGZAG** (the rope simulation folding surplus cable between fixed via points;
**invisible to the CSV schema**; nothing has cleared it). The control variable
throughout is **slack ratio = `leg_allocated_length` / `leg_straight_line_distance`**.
Stage 25 added eight `rope_*` columns to make the ZIGZAG observable; they were
built, verified behaviour-neutral, and then **REFUTED as a zigzag detector** —
they are a geometric restatement of slack ratio. **The code and the spec section
were kept deliberately. Do not revert either.** Two things remain open: the
exactly-**0.200000 m** clearance attractor (563 distinct positions, 295 episodes,
9 flights, 13 members — the only shell-constant claim the data supports, source
not identified), and the decisive experiment that was never obtained — **a
clean-wrapped frame at slack ratio > 4 with clearance < 0.6 m and the rope
visibly smooth**.

`LEG_TRACE_TRACKER_SPEC.md` is the schema spec for the instrument. Its Stage 25
section carries the same REFUTED/KEPT banner and was re-verified against the
shipped code on 2026-09-20.

---

## 5. Standing rules

These are not negotiable defaults; they exist because each one has already cost
something. The authoritative copy is `GODOT_PROJECT\grl-rov-simulator\CLAUDE.md`.

1. **Explicit-pathspec commits only.** `git add "<exact path>"`, file by file.
   **Never `git add -A`, `git add .`, `git add -u`, or a bare `git commit`.** The
   untracked flight CSVs total roughly 1.8 GB; one `git add -A` writes them into
   history irreversibly.
2. **Never commit:** `launch.bat`, any `live_flight_*.csv`, `.claude_output.txt`,
   anything under `assets\rov_model\`, or `%TEMP%` scratch.
3. **Never edit `launch.bat` at all**, and never add `--tether-debug` to it.
4. **Annotated safety tag BEFORE any risky change — mandatory, no exceptions.**
   Any change touching **`_find_via_points`** or **`_first_crossing_in_segment`**
   in `scripts/tms.gd` must begin with `git tag -a <name> -m "<what and why>"`
   **cut before the first edit** — creating it afterwards does not satisfy the
   rule, because the point is that the tag records the last-known-good HEAD. The
   report must then state the tag name, the SHA it points at, and the literal
   paste-ready revert command. Modifying those two functions also still requires
   **per-task authorization by name**; if a task seems to need it without saying
   so, stop and ask.
5. **Report to clipboard AND Notepad, every time.** Every report goes both to the
   Windows clipboard via `Set-Clipboard` and to
   `C:\ROV SIMULATOR WITH ADVANCED TRACKER\.claude_output.txt`, opened
   non-blocking in Notepad. Both, not either — Snyman runs several AI tools at
   once and loses clipboard contents to contention; the Notepad window on the
   taskbar is the notification he actually relies on. `CLAUDE.md` has the exact
   report format.
6. **Report disagreements rather than silently reconciling them.** If a task's
   stated path, figure or premise does not match what is on disk, use what is on
   disk and say so explicitly in the report.

---

## 6. Permanently untracked files

| what | where | why |
|---|---|---|
| `launch.bat` | repo root | machine-specific launcher; gitignored (`.gitignore:9`) |
| `live_flight_*.csv` | repo root, 23 files | flight telemetry, ~1.8 GB; gitignored (`.gitignore:10`) |
| `.claude_output.txt` | repo root | report drop; gitignored (`.gitignore:8`) |
| `%TEMP%\kink_audit\`, `%TEMP%\reelin_audit\` | outside the repo | analysis caches and pickles |
| `PLAYTEST_PENETRATION_LOG_*.txt`, `manual_flight_log_*.txt` | Godot project folder | gitignored |

**Every in-repo entry above is now covered by `.gitignore`, as of 2026-09-20** —
commit `5f21b80` added the `launch.bat` and `live_flight_*.csv` patterns, which
until then were held out of commits by pathspec discipline alone. (The `%TEMP%`
paths need no rule; they are outside the repo.) The explicit-pathspec commit rule
still stands on its own — the ignore file is a second line of defence, not a
replacement for it.

**The flight CSVs are not in git and are therefore not in any bundle backup.**
They exist only as loose files in the repo root on this machine. If they matter,
copy them somewhere else deliberately.

---

## 7. Known instrument quirks

Carry these into any analysis of the leg-trace CSVs.

- **The schema cannot see the ZIGZAG.** `kink_angle_deg` and `converged` describe
  the ROUTE polyline, never the rope between via points. Any earlier conclusion of
  "no effect" or "does not reproduce" that used them is a statement about route
  geometry only — narrower than it was written to be.
- **`converged` is a FRAME-level flag both routers share**, not a per-router
  outcome. Any DEFAULT-vs-NEW_SOLVER comparison built on it is refuted at source.
- **`ROPE_POINT_COUNT` is 27 for the entire tether at every length.** Spacing is
  ~0.4 m at 10 m of cable and ~11.5 m at 300 m. Anything finer than about two
  spacings is invisible to the simulation itself, so a null there means "not
  resolvable", not "not present". `rope_span_point_count` is on every row so this
  can be checked rather than assumed.
- **Duration masquerades as structure.** A parked ROV emits tens of thousands of
  identical rows; two positions alone account for 4.5% of the whole corpus. Use
  **cell-dwell >= 5 s = PARKED** and weight by **distinct (member, 0.01 m cell)**
  pairs. **Episode-level filtering DOES NOT WORK** — it left both known artifacts
  100% intact, because it averages a slow approach together with the park.
- **`live_clearance_surface_meters` = `live_clearance_meters` − 0.05** on all
  1,313,696 rows, zero exceptions. It is arithmetic, not independent evidence.
- **Column count varies across the corpus, 88 to 161**, depending on flight date;
  only the three 2026-08-21 flights and the two 2026-09-12 flights have the full
  161. **Index by column NAME, never by position**, when pooling files.
- **F9 toggle hazard.** Pressing F9 twice turns leg-trace logging off and back on;
  the OFF branch clears the CSV path, so the ON branch auto-generates
  `user://leg_trace_runtime_<unix>.csv` and the launch-supplied path is silently
  lost, unrecoverable from inside the session. On 2026-08-21 this split a flight
  across two files.
- **One CSV is header-only.** `live_flight_20260809_2212.csv` has zero data rows.
- **`--tether-debug` print-floods.** It is not usable as a general-purpose switch,
  and the six `perf_*` columns read `-1.0` on every row where it was not active.

---

## 8. Remote and backup state

- **`origin` → `https://github.com/rickussnymanlink-ai/ROV-Simulator-Advanced-Tracker.git`
  — LIVE, and as of 2026-09-20 a complete backup.** On that date the branch was
  pushed from `ccb84aa` to **`f79b9b1`** and **all eight tags were pushed for the
  first time**. Before that push origin carried one branch and no tags at all.
  The HANDOVER edit that rewrote this very section is one further commit, pushed
  immediately after. Check the live state with `git ls-remote origin` rather than
  trusting this paragraph's SHA — it is a snapshot.
- **`old-local-origin` → `C:/ROV_SIMULATOR-taut-route-solver` is DEAD.** That path
  no longer exists on disk. Do not fetch, push, or try to repair it.
- Local backups are git bundles written **outside** the repo, in
  **`C:\ROV_SIM_BACKUPS\`**, via `git bundle create <path> --all` so all
  branches, tags and the stash are included. Note the directory: the drive root
  `C:\` rejects file creation for this account, so a bundle cannot be written
  directly there. Two exist, **both kept deliberately** — do not delete either:

  | bundle | written | branch tip | size |
  |---|---|---|---|
  | `rov-sim-backup-20260920.bundle` | 2026-09-20 10:05 | `4f2e57b` | 70,860,789 bytes |
  | `rov-sim-backup-20260920b.bundle` | 2026-09-20 10:45 | `f79b9b1` | 70,862,466 bytes |

  Both verify clean and record a complete history. Restore with
  `git clone <bundle> <dest>`. **The flight CSVs are untracked and are therefore
  in neither bundle**, nor on origin.

Safety tags currently in the repo — all eight are now on origin and in both
bundles. **Six are annotated** (real tag objects with messages, satisfying the
CLAUDE.md safety-tag rule): `leg-trace-tracker-complete-pre-physics-changes`,
`pre-stage16-hysteresis-live`, `rope-shape-schema-pre`,
`stage16-item8-attempted-reverted`, `stage25-refutation-pre`,
`tether-winch-speed-tunable-pre`. **Two are LIGHTWEIGHT** — bare refs with no
message or tagger, which do **not** satisfy that rule:
`stage21-pre-implementation`, `stage22-pre-implementation`. They were left as
found; pushing them did not convert them.

---

## 9. NEXT

The upcoming focus is **game-world build work**:

- **Subsea structures**
- **Seabed and sea environment**
- **Fault diagnostics and troubleshooting**
- **An ROV model to be imported**

**Details for all four are not yet specified.** Nothing about scope, art
pipeline, file format, structure list or diagnostic model has been decided, and
none of it should be designed for in advance. Wait for the task. The
`assets\rov_model\` path is named in the standing do-not-commit rule but does not
exist yet.

Tether work is paused. Do not start new tether analysis, routing changes or CSV
column work unless a task asks for it by name.
