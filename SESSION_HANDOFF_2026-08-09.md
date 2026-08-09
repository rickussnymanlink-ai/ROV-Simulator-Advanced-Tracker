# Session Handoff — 2026-08-09

Written so a future chat session (Claude Code or otherwise) can get fully
oriented from disk alone, without relying on prior conversation context.
Everything below was verified by actually running the relevant command
at write-time (2026-08-09, ~01:00-01:30 local) — nothing is carried
forward from memory without a fresh check noted as such.

**LATEST UPDATE (2026-08-09, later same session) — OPEN ITEM #5 real-
flight reconfirmation + new HUD/gamepad tooling.** Two things happened
after the FINAL UPDATE below was written; this section is newer than
both stacked updates that follow it.

**(1) OPEN ITEM #5 status change.** Commit `27048b9` added a new,
read-only, no-code-change entry to `TETHER_INVESTIGATION_LOG.md`
(see that file's own "Live flight analysis — PostBackRightCollision
router-candidate penetration reconfirmed" section for the full
numbers — not re-derived here): `live_flight_20260809_2106.csv`
(159,193 rows) captured the **first independent real-flight
reconfirmation of router-candidate penetration at `ManifoldStructure
PostBackRightCollision` since the original historical -0.134m event**
— 3 negative `penetration_depth_meters` rows (deepest `-0.103060m`,
t=292.370s), the ONLY negative rows anywhere in the whole file. Item
#5 **stays OPEN**: at all 3 frames, `live_clearance_meters` (the true
rendered-rope reading) stayed comfortably positive, and a whole-file
scan found zero rows anywhere with `live_clearance_meters` or
`live_clearance_surface_meters` negative — the rendered rope a pilot
actually sees still has never been observed crossing zero clearance
against a post. Real, if partial, progress (independent reconfirmation
at the flagged member, richer diagnostics than the original finding
had), not a resolution.

**(2) New tooling built this session, none of it touching
`tms.gd`/routing code** — committed together as `30b1251` (non-tether-
routing UI/UX work, one commit, explicit pathspec, `project.godot` +
`scenes/main.tscn` + `scripts/gamepad_calibration.gd` +
`scripts/hud_telemetry.gd` + `scripts/speed_control_panel.gd`):
- `launch.bat` (repo root) — one-command GUI launcher; fixes the
  `%time%` leading-space bug and auto-names the `--leg-trace-csv=`
  output from the current date/time.
- HUD FLIGHT DATA diagnostics panel (`hud_telemetry.gd`/`main.tscn`)
  — compact on-screen Phase 1 readout (POS/MEMBER/CLEARANCE/CLEARANCE
  SURF/TETHER/KINK/FPS-DT), positioned right of the camera boxes, for
  screenshot-based debugging without opening the editor. Phase 2
  (per-member `margin_x`/`margin_z`/`penetration_depth_meters`/
  `contact_multiplicity`) was confirmed NOT externally readable
  without a new `tms.gd` exposure — not implemented, not authorized.
- Gamepad deadzone/curve tuning (`gamepad_calibration.gd`) — fixes
  reported joystick oversensitivity on the lateral/vertical axes only
  (surge/yaw untouched). Locked defaults: `deadzone=0.03`,
  `curve=2.5`, pilot-confirmed live. Sliders remain tunable via the
  SPEED CONTROLS panel, which now starts hidden by default — F8
  toggles the whole panel visible/hidden, sliders stay live either
  way. Math note: the deadzone/curve remap is a verified TRUE identity
  at `curve=1.0` for any deadzone value, so surge/yaw and sway/heave's
  own pre-tuning defaults were confirmed byte-identical to the old
  hardcoded behavior before these new defaults were ever set — no
  accidental behavior change on any axis. (This was worked out and
  verified algebraically during the session itself; it was not written
  up as a separate design doc, so there is nothing else to point to
  for that math beyond this paragraph.)

**(3) Fresh git state, actually run just now (not carried forward):**
```
$ git log --oneline -5
30b1251 Add HUD FLIGHT DATA diagnostics panel and tune gamepad deadzone/curve
27048b9 Log: PostBackRightCollision router-candidate penetration reconfirmed in real flight (OPEN ITEM #5)
eeb1aff Session handoff: final update -- precise two-location state, backup clone one commit behind primary
65b6975 Log: final session handover -- OPEN ITEM #5 top warning, confirmed two-location final state, open items summary
201bfe3 Update reporting-protocol path after worktree removal

$ git tag -l
leg-trace-tracker-complete-pre-physics-changes
pre-stage16-hysteresis-live
stage16-item8-attempted-reverted

$ git status
On branch tether-taut-route-solver
Your branch is ahead of 'origin/tether-taut-route-solver' by 18 commits.
Untracked files: launch.bat, live_flight_20260809_2033.csv,
live_flight_20260809_2106.csv, live_flight_20260809_2151.csv,
live_flight_20260809_2212.csv, live_flight_stage13_full.csv
```

**(4) Two-Claude-Code-session workflow note.** Tonight's session ran
two parallel Claude Code terminals against the same repo — one
producing the `TETHER_INVESTIGATION_LOG.md`/OPEN ITEM #5 commits above,
the other producing the HUD/gamepad tooling above. They worked without
conflict because they touched fully disjoint files. Flagging this as a
real, currently-in-use pattern: if a future session sees unexpected
uncommitted changes appear mid-task that it didn't make itself, that
happened once tonight and was correctly identified as the OTHER
session's own legitimate in-progress work, not corruption — check
`git status`/file contents for a plausible independent origin before
assuming something went wrong.

**(5) Restating the TOP WARNING (Section 1 below) — still the
priority, but don't undersell tonight's actual finding.** OPEN ITEM #5
is still open and is still what the next task on this branch should
return to. But tonight did make real progress on it specifically: the
first independent real-flight reconfirmation of the exact symptom
since the original event, with a materially richer diagnostic picture
than that original finding had. The core open question — does the
rendered rope a pilot actually sees ever cross zero clearance against a
post — remains unanswered, not because nothing happened tonight, but
because this session's own new data point still didn't answer it
either way.

---

**UPDATE (2026-08-09, later same session) — the broken worktree Section
2 describes below no longer exists.** `C:\ROV_SIMULATOR-taut-route-
solver` was properly removed via `git worktree remove` (after repairing
its own stale pointer file first, which surfaced one small uncommitted
change — a cross-reference note — committed before removal so nothing
was lost). Do not try to `cd` there or repair it — Section 2's own
description of it is kept below as an accurate historical record of how
the breakage was diagnosed, not as a live instruction. The two clones
(this repo and `C:\CLAUD ROV SIMULATOR WITH ADVANCED TRACKER`) remain
the two real locations, each independently holding the full Stages 1-16
history the removed worktree's own Stages 1-10 were always a strict
subset of. `CLAUDE.md`'s own reporting-protocol path has also been
updated accordingly (Section 6/7 below still name the old path in a few
places as historical narrative — the CURRENT, live instruction is
`C:\ROV SIMULATOR WITH ADVANCED TRACKER\.claude_output.txt`, per
`CLAUDE.md` itself).

**FINAL UPDATE (2026-08-09, session close) — precise final state,
verified fresh:** `Test-Path "C:\ROV_SIMULATOR-taut-route-solver"` →
`False`, confirmed. **There are now exactly two locations**, not three —
`C:\ROV SIMULATOR WITH ADVANCED TRACKER` (primary) and `C:\CLAUD ROV
SIMULATOR WITH ADVANCED TRACKER` (independent backup). The backup is
**one commit behind primary** (`30369cc`, missing only commit `201bfe3`,
the `CLAUDE.md` path-fix above — nothing tracker/investigation-related
is missing) — disclosed precisely rather than claimed as an identical
HEAD. **No remaining GIT dependency on `C:\GEMINI ROV SIMULATOR`** — it
was touched exactly once, to remove the stale worktree's own
registration entry, and neither repo's own history/commits/branches
depend on it in any way. It IS still where the shared Godot engine
binaries physically live (Section 2's own corrected launch-command
paths above remain accurate for that reason alone, unrelated to the
now-fully-resolved worktree/git dependency) — a different, unrelated
fact from the git-dependency question, not a residual coupling.

---

## URGENT, UNPLANNED DISCOVERY — read this before anything else below

While gathering facts for this handoff, the following was found and is
**not** related to the tracker/hysteresis work this document otherwise
describes. Flagging it here because it will silently break the next
session's own environment assumptions if not read first.

**`C:\ROV_SIMULATOR` (the shared Godot engine install + the ORIGINAL
repo's own main git directory) no longer exists at that path.** It has
been renamed to **`C:\GEMINI ROV SIMULATOR`** — confirmed independently
via PowerShell `Test-Path`/`Get-ChildItem` and via `git -C "C:\GEMINI ROV
SIMULATOR" worktree list`, which shows it as the real main repo now. This
appears to be Snyman's own multi-tool workflow (CLAUDE.md already
documents "Snyman runs multiple AI tools at once") — the renamed
directory now also contains a `GEMINI_GODOT_PROJECT` folder and is
currently checked out on a DIFFERENT branch, `GEMINI-ROV-SIMULATOR-MAIN`
(commit `dc4f869`), not `tether-taut-route-solver`. This is presented as
an observed fact, not a problem to fix — no repair was attempted.

**Two concrete consequences for any future session:**

1. **The original repo's own git worktree at `C:\ROV_SIMULATOR-taut-
   route-solver` is currently BROKEN.** Its own `.git` file is a
   worktree pointer (`gitdir: C:/ROV_SIMULATOR/.git/worktrees/ROV_
   SIMULATOR-taut-route-solver`) that references the OLD, now-nonexistent
   path. Running `git` directly inside that directory fails with `fatal:
   not a git repository: (NULL)`. The files themselves are all still
   physically present and untouched — only git commands run FROM INSIDE
   that directory are affected. **Confirmed NOT lost**: `git -C "C:\GEMINI
   ROV SIMULATOR" worktree list` can still see it and reports its HEAD as
   commit `19efb4c` on branch `tether-taut-route-solver` — read on for why
   that number is correct, not stale. **Likely one-line fix, NOT
   attempted this session**: `git -C "C:\GEMINI ROV SIMULATOR" worktree
   repair "C:\ROV_SIMULATOR-taut-route-solver"` (or manually rewrite that
   directory's own `.git` file to point at `C:/GEMINI ROV SIMULATOR/.git/
   worktrees/ROV_SIMULATOR-taut-route-solver`) — untested, offered as the
   likely fix, not verified to work.
2. **CLAUDE.md's own documented Godot executable path
   (`C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64*.exe`) is currently
   STALE in both repos.** The binaries now live at `C:\GEMINI ROV
   SIMULATOR\GODOT\Godot_v4.3-stable_win64.exe` /
   `..._console.exe`. Every launch command below has been updated to the
   CURRENT working path — do not blindly trust CLAUDE.md's own literal
   text on this point until it's updated or the directory is moved back.

**Task follow-through affected by this**: the task that produced this
handoff also asked for a short pointer note to be committed into the
ORIGINAL repo's own `TETHER_INVESTIGATION_LOG.md`. The note was written
to disk at that file's real path (see below), but **could not be
committed** — `git commit` fails there for exactly the reason above. It
sits as a real, uncommitted change on disk, ready to commit as soon as
the worktree is repaired.

---

## 1. TOP WARNING — the original goal has NOT been fixed

**The reason this whole tracker/investigation effort exists is OPEN ITEM
#5: the tether visibly cutting through vertical posts.** It is still
open. Nothing since it was diagnosed — the entire leg-trace tracker
(Stages 1-16), the kink-oscillation investigation (Stages 15-16), and
the plate wide-axis hysteresis attempt (Item 8, implemented and
reverted) — has advanced it. All of that work was legitimate and is
documented below, but **the next task on this branch should return to
OPEN ITEM #5 directly** rather than continuing down either of the two
side-investigations that grew out of it.

OPEN ITEM #5's own current, real text (pulled fresh from
`TETHER_INVESTIGATION_LOG.md`, not summarized — see Section 3 below for
the full quote): posts show genuine, sustained penetration (up to 13.4cm
deep, sustained 23 consecutive frames) that the plate anti-clip guarantee
does not catch, confirmed in real flight data — but the root cause is
still open, and no synthetic repro has yet reproduced actual post
penetration to test a fix against.

---

## 2. Repo situation — verified fresh, not assumed

There are now effectively **three** locations, not two — see the URGENT
section above for why. All commands below were actually run.

### The clone — `C:\ROV SIMULATOR WITH ADVANCED TRACKER` (fully working)

```
$ git -C "C:\ROV SIMULATOR WITH ADVANCED TRACKER\GODOT_PROJECT\grl-rov-simulator" log --oneline -5
4eafec8 Stage 16, Item 8: real plate wide-axis hysteresis fix -- implemented, tested, REVERTED (not shipped)
43cef68 Stage 16, Items 1-7: substep kink snapshots, reseed tracking, session timestamp, post-penetration tag, hysteresis shadow diagnostic, harness provenance, HUD-only kink smoothing
2164010 Stage 15: kink_nearest_sample_index -- direct test of the index-flip hypothesis, largely disconfirmed
24bcc2c Stage 14: implement HUD worst-clearance mirror -- 88 to 91 columns
4517005 Stage 14 design: HUD worst-clearance mirror, root-causing the ~2s WORST THIS RUN offset
```

Branch: `tether-taut-route-solver`. Working tree clean except one
pre-existing untracked file (`live_flight_stage13_full.csv`, a smoke-test
artifact, gitignored-in-spirit but not yet added to `.gitignore`). Leg-
trace tracker: **98 columns**. This is where Stages 11-16 all happened —
none of it exists on the original branch.

- **cd for Claude Code**: `C:\ROV SIMULATOR WITH ADVANCED TRACKER\GODOT_PROJECT\grl-rov-simulator`
- **Editor**: `"C:\GEMINI ROV SIMULATOR\GODOT\Godot_v4.3-stable_win64.exe"` (path corrected, see URGENT section)
- **Headless**: `"C:\GEMINI ROV SIMULATOR\GODOT\Godot_v4.3-stable_win64_console.exe" --headless --path . --quit`

### The original branch's worktree — `C:\ROV_SIMULATOR-taut-route-solver` (files intact, git currently broken)

Direct `git log`/`git status` inside this directory currently fails
(`fatal: not a git repository: (NULL)`) — see URGENT section for why and
the likely fix. Its real state, read via `git -C "C:\GEMINI ROV
SIMULATOR" worktree list` (the renamed main repo can still see it):

```
C:/ROV_SIMULATOR-taut-route-solver 19efb4c [tether-taut-route-solver]
```

`19efb4c` = `"Log: pointer to PLATE_TIEBREAK_HYSTERESIS_DESIGN.md (OPEN
ITEM #6)"` — **this is not stale worktree-admin data, it is the exact
fork point**: the clone's own very next commit after this one
(`1911fff`, `"Make window title unmistakably distinct from the original
branch"`) is the clone's first clone-only commit. In other words: **the
original branch has had ZERO commits since the clone was created** —
Stages 11-16 exist ONLY in the clone, confirmed by this exact match, not
assumed. Leg-trace tracker there: **73 columns** (Stages 1-10 only).

- **cd for Claude Code**: `C:\ROV_SIMULATOR-taut-route-solver\GODOT_PROJECT\grl-rov-simulator` (git commands will fail here until repaired; file edits/reads work normally)
- **Editor / Headless**: same corrected paths as above (`C:\GEMINI ROV SIMULATOR\GODOT\...`)

### The renamed main repo — `C:\GEMINI ROV SIMULATOR` (new discovery, separate line of work)

```
$ git -C "C:\GEMINI ROV SIMULATOR" log --oneline -5
dc4f869 Fix tether routing solver kinks by passing multi-point local tangents to wrap passes
8c0c651 Add remaining Gemini simulator controller, scenes, and project configurations
e3643ca Add Gemini tether physics, TMS logic, and telemetry data logger
e30ce56 Fix speed control panel wire slider null check
b32308b Replace endpoint sign-flip correction with an LRA-style bound (attempt #3, genuinely mixed result)
```

Branch: `GEMINI-ROV-SIMULATOR-MAIN`. Working tree has substantial
uncommitted changes (many deleted/modified files under `GODOT_PROJECT/
grl-rov-simulator/`, a new `GEMINI_GODOT_PROJECT/` untracked directory) —
**this looks like an actively in-progress, separate AI-tool session's
own work area, not something to touch.** Mentioned here only because it
explains the URGENT section above and because the `tether-taut-route-
solver` branch (i.e. the original repo's own history) technically still
lives inside this same repo's object database and could be checked out
directly from here if the worktree repair path is never taken — not
attempted or recommended without Snyman's own direction, since this
directory has its own active, uncommitted work that must not be
disturbed.

---

## 3. The three open items — real current text, pulled fresh from `TETHER_INVESTIGATION_LOG.md`

Quoted directly from the file (line numbers as of this session), not
summarized from memory.

### OPEN ITEM #5 — tether cutting through posts (THE ORIGINAL GOAL, still open)

> 5. **NEW, real, confirmed via real flight data (2026-08-08, "Post
>    anti-clip investigation" above): posts show genuine, sustained
>    penetration the anti-clip guarantee does NOT catch for plates, ever.**
>    1,150/11,348 (10.1%) of all post-engaged rows across every session's
>    live-flight data show `boundary_classification=INSIDE`, deepest
>    -0.134m (13.4cm), sustained 23 consecutive frames (~0.87s) with
>    `converged=true` throughout — vs. 0/60,000 negative readings for
>    plates across the same data. Looks like a sustained ROUTING-decision
>    issue (same bad via-point candidate re-selected frame after frame)
>    rather than a one-off physics-tunneling glitch, based on low
>    `tunneling_risk_ratio` for most of the episode — but this is
>    inference from available diagnostics, not a confirmed root cause. A
>    synthetic `--rope-test-orbit` stress test did NOT reproduce actual
>    penetration for either posts or plates, and found plates hit
>    `tunneling_risk_ratio`>1.0 nearly 10x MORE often than posts under
>    matched fast-motion conditions — the synthetic sweep and the real
>    event appear to be probing different mechanisms, not measuring the
>    same thing two ways. Does NOT satisfy any "posts are safe, assume
>    no-clip" premise for future kink/oscillation work — this is a
>    genuinely separate, open investigation thread, not yet root-caused,
>    no implementation attempted.
>    **UPDATE (2026-08-08, Stage 8, `live_clearance_meters` added):** the
>    tool needed to answer this item's own open question now exists and
>    is validated — but the question itself is STILL OPEN. ... Needs
>    either a new live-flight capture or a repro that actually achieves
>    negative `penetration_depth_meters` for a post before this item can
>    close.

**Status: OPEN. No implementation attempted. This is where the next
session should focus.**

### OPEN ITEM #6 — plate wide-axis tie-break flicker

> 6. **NEW, root-caused (Stage 10, 2026-08-08): the plate wide-axis tie-
>    break has zero deadband against noise-level path-direction ties,
>    producing rapid `chosen_wide_axis` flicker (823/1516 rows, 54%) ...**
>    ...
>    **UPDATE (Stage 16, 2026-08-09): IMPLEMENTED, TESTED, REVERTED —
>    STILL OPEN, worse than believed.** The design above was built exactly
>    as specified and its own mandatory five-pass verification (Pass 4,
>    real-world relevance, the exact same class of 45°-diagonal repro used
>    to find this bug originally) found it makes the REAL rope shape
>    measurably MORE kinked, not less (median `kink_angle_deg` 8.4°→27.2°,
>    frac>20° 31%→80%), even though it correctly eliminates the diagnostic
>    flip-rate (54%→0%) it was built to target. See this file's own Stage
>    16 entry below for full numbers, root-cause hypothesis, and candidate
>    next directions — none implemented or design-reviewed yet. The
>    flicker itself is real and still unfixed; this specific fix is now
>    known not to be a net improvement, not merely "not yet validated."

**Status: OPEN. Root cause known, one candidate fix tried and reverted
(see Section 4). Do not re-attempt the same design without addressing
the finding first.**

### OPEN ITEM #7 — `kink_angle_deg` "converged-but-oscillating" swings

> 7. **NEW, OPEN (Stage 15, 2026-08-08): `kink_angle_deg`'s "converged-but-
>    oscillating" swings (52-106.3° peaks across 4 flights) are NOT
>    primarily explained by the nearest-rope-sample index flipping ...**
>    ...
>    **UPDATE (Stage 16, 2026-08-09): narrowed, still open.** The exact
>    diagnostics Stage 15 proposed (pre-/post-substep kink snapshots,
>    `reseed_count`) were added and run against a real repro (60 big
>    jumps): 37/60 already diverge in the PRE-substep snapshot (pointing at
>    curve construction), 38/60 ALSO diverge further between pre- and
>    post-substep within the same frame (pointing at the correction loop) —
>    both real, frequently overlapping, not one clean single cause. 0/60
>    coincided with a reseed event — reseeding is ruled out as the
>    mechanism for this data. Remaining candidate: the correction/
>    iteration loop's own per-substep reshaping is implicated in the
>    majority (38/60) of cases; the reference-curve-construction side
>    (37/60) is implicated in a similar fraction — likely BOTH are real,
>    separate contributors rather than a single root cause.

**Status: OPEN, narrowed but not closed. This is a diagnostic/cosmetic
issue (kink angle reporting), not the original clipping bug — lower
priority than #5.**

---

## 4. Item 8's full negative finding — reference, not duplicated here

Item 8 (the real plate wide-axis hysteresis fix for OPEN ITEM #6) was
implemented exactly per `PLATE_TIEBREAK_HYSTERESIS_DESIGN.md`'s own
Step 3 mechanism, then put through the mandatory five-pass verification.
Pass 4 (real-world relevance, the exact 45°-diagonal repro the design's
own Run A used to justify the fix) found it measurably **worsens** real
`kink_angle_deg` behavior (median 8.4°→27.2°, frames >20° kink 31%→80%,
moderate churn 17%→58%) despite correctly eliminating the diagnostic
flip-rate (54%→0%) it targeted. Per explicit instruction, it was
reverted rather than shipped.

**Full numbers, the five-pass detail, and three un-evaluated candidate
next directions (corner-blend-aware hysteresis; an adaptive/shrinking
deadband; distinguishing persistent from momentary ties) are in
`TETHER_INVESTIGATION_LOG.md`'s own "Stage 16" entry** — not repeated
here. The exact reverted code is preserved at git tag `stage16-item8-
attempted-reverted` (clone only) for reference.

---

## 5. Banked idea — taut-string/elastic-band resampling (not pursued)

Recorded here for the first time this session, not previously written
down anywhere in this repo's own docs (confirmed by grep before writing
this) — a candidate alternative approach for if the current via-point/
box-tie-break routing model keeps producing hard-to-fix edge cases
(OPEN ITEM #5/#6 both stem from the same general family: a discrete,
per-member routing decision that can be ambiguous or wrong near a
geometric edge case).

**The idea**: instead of routing via discrete via-points selected per
member with axis/edge tie-breaks, resample the tether as a dense,
roughly-uniform-spacing polyline (like a taut string or elastic band
pulled tight around obstacles) and let EVERY sample point independently
resolve its own local collision response, rather than making one
discrete "which via-point, which axis" decision per member per frame.
The correctness bound would be: sample spacing must be `<= half the
minimum real obstacle gap` in the scene (so no obstacle feature is ever
thinner than the resampling can "see" between two adjacent points) —
this gives a concrete, checkable design constraint rather than a vague
"enough samples" heuristic.

**Not designed, not evaluated, not attempted.** Flagged only as a
direction to consider if the current per-member discrete-decision model
keeps producing edge cases like OPEN ITEM #6's own reverted fix. **Touches
the same routing-code authorization tier as OPEN ITEM #5/#6** — any real
attempt would mean touching `_find_via_points`/`_first_crossing_in_
segment`/`_closest_point_on_box_boundary_3d`-level code (likely a much
larger rewrite than either, since it would replace the via-point model
rather than patch it), and would need the same explicit, function-named
authorization this branch's standing rules already require before any
such change, plus a full fresh design document of its own before any
code is written — this is a bigger undertaking than either open item's
existing candidate fixes, not a quick alternative to try casually.

---

## 6. Standing rules — accumulated this session, still apply

- **DEFAULT protection**: `_find_via_points` and `_first_crossing_in_
  segment` (DEFAULT router's own protected path) need their own,
  separately-named explicit authorization before any edit — general task
  authorization for "fix OPEN ITEM #N" does NOT cover touching these two
  functions specifically.
- **Mandatory five-pass verification for any REAL (non-diagnostic)
  behavior change**: (1) build, (2) adversarial recheck via a genuinely
  different method than used during implementation, (3) regression
  battery, (4) real-world relevance — re-run the actual original repro,
  measure before/after, don't assume, (5) fresh audit — regenerate every
  reported number from scratch a second time. Diagnostic-only/tracer-
  logging changes don't need this (they're gated behind `--leg-trace`
  and provably inert otherwise), but anything touching real routing/
  solver behavior does. This is what caught Item 8's own regression —
  do not skip it to save time.
- **Explicit pathspec only, every commit**: never `git add -A`/`git
  commit -a`. Stage exactly the files a task's own diff touches.
- **Auto permission mode is active this session**: reasonable calls get
  made without stopping to ask, but genuinely destructive or workaround-
  style actions (e.g. a working-tree file swap outside the normal edit
  tool, attempting to repair the broken worktree found above) get
  declined by the environment's own safety controls rather than pushed
  through — respect that boundary, don't work around it.
- **Screenshot/visual verification is unreliable in this environment**:
  the headless `--screenshot` harness combined with `--leg-trace` timed
  out repeatedly this session. Code review + a clean headless smoke test
  (`--quit`, no screenshot) is the fallback — disclose when a UI/HUD
  change was NOT visually confirmed, don't claim it was.
- **`--rope-test-obstacle` has a known, pre-existing hang issue** —
  reconstruct its own internal offset/slack manually via plain `--rope-
  test` instead (read `_debug_rope_test.gd`'s own `_obstacle_target_*`
  handling to get the exact numbers, don't guess — this is how the exact
  45°-diagonal repro for Item 8's own Pass 4 was reconstructed).
- **Reporting protocol**: every task ends with a full report copied to
  clipboard AND written to `C:\ROV SIMULATOR WITH ADVANCED TRACKER\
  .claude_output.txt` (this repo's own root — updated 2026-08-09 after
  the old target, the worktree described in Section 2 below, was
  removed; see CLAUDE.md's own "Standing instructions" section, also
  updated, for the current exact format), opened in Notepad.

---

## 7. Key files — one-line descriptions

- **`TETHER_INVESTIGATION_LOG.md`** (repo root) — the primary "what was
  tried and found" log, one dated entry per stage/investigation, plus a
  running numbered OPEN ITEMS list at the very end. Start here for
  history; this handoff is a snapshot, that file is the living record.
- **`LEG_TRACE_TRACKER_SPEC.md`** (repo root) — the tracker's own design
  spec, one section per stage, specifying exactly what each CSV column
  means and why. Read a stage's own section before touching any column
  it defines.
- **`POST_EDGE_CONSISTENCY_DESIGN.md`** (repo root) — design-only
  document for extending the plate edge-consistency fix to post-shaped
  members; relevant background reading for OPEN ITEM #5 (posts), not yet
  authorized or implemented.
- **`PLATE_TIEBREAK_HYSTERESIS_DESIGN.md`** (repo root) — the OPEN ITEM
  #6 hysteresis design; now has an UPDATE header noting it was
  implemented, tested, and reverted — read the update before treating
  its own Steps 1-3 as still-current guidance.
- **`SESSION_HANDOFF_2026-08-09.md`** (repo root, this file) — this
  handoff. If a newer-dated handoff file exists alongside this one, that
  one supersedes this one; check the repo root for a later date first.

---

## 8. Git tags — confirmed via `git tag -l`, not assumed

```
$ git -C "C:\ROV SIMULATOR WITH ADVANCED TRACKER\GODOT_PROJECT\grl-rov-simulator" tag -l
leg-trace-tracker-complete-pre-physics-changes
pre-stage16-hysteresis-live
stage16-item8-attempted-reverted
```

**Note**: the task that produced this handoff expected a tag named
`pre-stage11-comprehensive-tracker` — no such tag exists. The actual tag
serving that role (marking completion of the original 5-stage tracker,
right before Stage 11's own clone-only work began) is:

- **`leg-trace-tracker-complete-pre-physics-changes`** → commit `5891ca5`,
  `"Log 06b5a60..df4ce8a: leg-trace tracker (5 stages + fixes) + OPEN
  ITEM #1 investigation"`. Marks the original 5-stage tracker's own
  completion, before Stage 11+'s clone-only work began.
- **`pre-stage16-hysteresis-live`** → commit `43cef68` (Stage 16, Items
  1-7). Tagged immediately before Item 8's shared-code change, per this
  branch's own standing practice of tagging before any real routing-code
  edit.
- **`stage16-item8-attempted-reverted`** → preserves the exact Item 8
  code (member-keyed `_wide_axis_hysteresis_state`, the new `resolved_
  wide_axis` parameter threading) as it existed when reverted — not
  reachable from any branch, only from this tag. `git show --stat
  stage16-item8-attempted-reverted` to inspect; `git diff pre-stage16-
  hysteresis-live stage16-item8-attempted-reverted -- scripts/tms.gd` to
  see exactly what Item 8 changed.

All three tags exist only in the clone (`C:\ROV SIMULATOR WITH ADVANCED
TRACKER`) — none exist in the original repo's own history (confirmed:
its tip, `19efb4c`, predates all three).
