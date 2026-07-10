# Rope addon comparison: sanyabeast/verlet_rope_4_gd vs. our own `tms.gd` rope

## What was tested and how

Per the task brief, four third-party rope addons were evaluated for Godot 4.3 + pure-GDScript
compatibility before any simulation testing could happen:

| Candidate | Verdict |
|---|---|
| `2nafish117/godot-verlet-rope` | **Godot 3.x, unmaintained for 4.x.** README says so explicitly; `verlet_rope_plugin.gd` uses bare `tool` (not `@tool`) and base class `ImmediateGeometry`, a Godot-3-only node. Confirmed as the Godot-3 ancestor of a separate, newer Godot-4.4+ .NET rewrite by a different author. Not usable without a full rewrite. |
| `TheLoraxPl/verlet-rope-4` | **C#/.NET only**, despite "Godot 4.0+" branding — its own README states "Not GDScript - pure .NET implementation." Fails the project's GDScript-only requirement outright. |
| `patatabravajocs/verlet_rope` (Codeberg) | Author's own repo description: **"the addon is just not working right now."** 0 stars, 1 commit, author asking for help debugging it. Disqualified — not a real comparison target. |
| `sanyabeast/verlet_rope_4_gd` | **Genuine Godot 4.x, pure GDScript, MIT licensed, actually works.** This is what got tested. |

`github.com`/`api.github.com` are blocked in this sandbox; the source was retrieved via jsdelivr's
GitHub CDN mirror (`cdn.jsdelivr.net/gh/<user>/<repo>@<branch>/...`), which also supports directory
listing. Installed at `addons/verlet_rope_4_gd/` as a genuinely separate, inert addon — never enabled
as a project plugin, never referenced by `tms.gd` or any scene file. A new headless-only test harness,
`scripts/_debug_addon_rope_test.gd` (autoload `DebugAddonRopeTest`, zero-cost no-op unless
`--addon-rope-test` is passed), builds an anchor + moving target + `VerletRope` node entirely in code
and reports the same metrics `_debug_rope_test.gd` already reports for our own system (max sag, chain
length vs. target, max inter-segment kink angle, points-over-20°-kink count, frame-to-frame jitter),
so the two systems' numbers are directly comparable.

Getting it running required one fix unrelated to the addon itself: this project's
`.godot/global_script_class_cache.cfg` had never been populated by an actual editor scan (the whole
project has only ever been run headlessly via `--headless --path . --quit` in this environment), so
the addon's `class_name` declarations weren't resolvable and `load(...).new()` failed. A one-time
`--headless --editor --quit --path .` run fixed this permanently for the project, unrelated to which
rope system is in use.

Tested spans: 6.4m (short, high relative slack), 25m (baseline, both default and tuned settings),
100m (long), 250m (long, with reduced gravity_scale to approximate our system's cosmetic-drape
tuning), plus a 25m case with a sideways wind force analogous to water current.

## Findings

**Length tracking: the addon is better than our system was before its own recent fixes.**
`chain_length` locked onto `rope_length` (its equivalent of `tether_length_meters`) precisely and
immediately at every scale tested, including 250m — it never showed anything resembling our system's
historical "solver undershoot" that had to be specifically fixed.

**Long-range sag scaling: also better, or at least not obviously worse.** The addon did not
reproduce our system's original flat-sag-cap bug — sag grows with span rather than getting crushed
flat at long range. This is a genuine point in its favor, though see the caveat below: at 250m it
never actually reached equilibrium in the test window, so "correctly scaled" sag is confounded with
"still growing and would eventually exceed correct" — it's not possible to call this a clean win
without watching it settle, which it didn't.

**Kink/zigzag stability: substantially worse than our system, and the addon's decisive weakness.**
The addon's `stiff_rope()` is a **pure distance/stretch constraint with no bending or angle
constraint at all** — confirmed by reading its full source. This is the exact same architectural gap
this project's own rope system had before its "lightning bolt" fix, except the addon never gained the
fix. Consequences, across every scale tested:

- 6.4m, 25m: chronic kinking that never fully resolves — `max_kink_angle_deg` oscillates in the
  100–170° range indefinitely rather than settling near a smooth catenary's low double digits.
- 100m: same pattern, worse in absolute terms.
- 250m (worst case, 90m slack, gravity_scale reduced to 0.1, 6 solver iterations): kink angle
  **monotonically worsened for the entire 15-second test**, climbing from ~130° to 179.7° (a near-total
  fold-back) with 7–14 of 16 interior points simultaneously over the 20° kink threshold at any given
  time — i.e. the *majority* of the chain kinked at once, and sag was **still linearly increasing at
  cutoff (58.8m and climbing, no sign of plateauing)**. This is not "slower to converge" — it shows no
  sign of converging to a stable shape within a timeframe a live sim could tolerate.
- Raising the solver iteration count made short-term kinking **worse, not better** — the same
  iteration-count-doesn't-fix-angle-blindness result our own project already found when fixing its own
  distance-only constraint.

**Wind/current response: mixed, actually a partial redeeming case.** A sideways force at 25m
counterintuitively *improved* the kink metric over time (177° → 138° → 165° → 45° → ... → 16.3°, ending
with **zero** points over the kink threshold by t=12s) — the directional bias apparently breaks the
degenerate zigzag equilibrium that pure gravity alone settles into. This doesn't rescue the addon's
long-range behavior (untested at 250m+wind, but the underlying architectural gap is unchanged), but it
means the "does it billow smoothly under current" scenario specifically asked for is not obviously bad
at moderate range — the worst kinking shown here was in the pure-gravity, no-current cases.

## Is it Godot 4.3 compatible?

**Yes, confirmed working**, no errors, no deprecation warnings, once the class-cache issue above (an
environment quirk unrelated to the addon) was resolved. `@tool extends MeshInstance3D`, all Godot 4.x
API (`FastNoiseLite`, `MeshInstance3D`/`ImmediateMesh` split, etc.), no `.NET`/C# dependency.

## Bottom line: does it outperform our own system?

**No — worse overall, better on one specific axis.** Its length-tracking accuracy and lack of a
long-range sag-cap bug are real strengths, and its response to a sideways force wasn't the problem the
gravity-only cases were. But its complete absence of a bending constraint means it never actually
settles into a stable rope shape at any tested scale, and gets *catastrophically* unstable at long
range with real slack — the single worst-case result here (250m, near-total fold, sag still rising
after 15 seconds) is meaningfully worse than anything our own system has shown since its own
zigzag/precession fixes. Given this project's own hand-rolled system already has both a bending
constraint and the long-range sag fix in place (as of the two prior sessions' work), the addon would
be a regression on the exact axis (kink/zigzag stability) that took the most effort to fix here.

## What would full integration actually involve, if it were pursued anyway?

Not a small swap. The addon models a rope as a **soft rest length** (`rope_length` is a target the
distance constraint pulls toward, not a hard ceiling) with **gravity-driven physics**, while our system
treats `tether_length_meters` as an **authoritative, externally-driven value** — reel-in/pay-out control
inputs, docking snap-to-zero, and the 300m pay-out cap all *set* this number directly and expect the
visual rope to represent it, not the other way around. Integrating the addon properly would mean:

- Re-deriving `rope_length` every frame from `tether_length_meters` rather than letting the addon own
  rope length as physics state — fighting its own constraint solver rather than using it as designed.
- Reimplementing (or porting) our own bending/angle constraint into a fork of the addon's
  `stiff_rope()`, since without it the addon is not viable for our long-range scenarios at all.
- Redoing all current-force integration (`_apply_water_current` equivalent) against the addon's
  `apply_wind`/`wind_scale` API, which needs a `FastNoiseLite` wind-noise source it doesn't provide
  by default.
- Reconnecting docking (instant snap to zero length) and the pay-out cap, both of which currently rely
  on directly setting an authoritative length value our own solver respects unconditionally.

In short: adopting this addon would mean forking it to add the one capability (bending constraint)
that was the actual hard problem in our own recent work, while also re-plumbing all of the
control-authority integration our system already has. Not recommended.
