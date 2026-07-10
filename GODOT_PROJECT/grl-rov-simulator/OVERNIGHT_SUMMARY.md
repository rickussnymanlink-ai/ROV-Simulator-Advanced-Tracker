# Tether rope flapping/precession fix — summary

This supersedes the previous `OVERNIGHT_SUMMARY.md` (an earlier quality pass on the same tether/rope system — tube rendering, thickness, robustness checks). This session fixes a real bug found during live testing of that work: the tether visibly "flapped"/oscillated while settling after pay-out, even with water current strength at 0.

## Root cause (from the research pass immediately before this one)

Confirmed via `DebugRopeTest` point-position dumps (not the jitter metric, which had its own bug — see below) that this was a genuine simulation-level instability, not a rendering artifact: a chain point was swinging by over 1.5m, repeatedly, with no sign of settling, specifically in short-span/high-relative-slack scenarios (a 25m span with low relative slack was already rock-stable; a 6.4m span forced to carry ~40% of its length as excess slack was not).

The mechanism: gravity (and current) only ever define which way is *down* — never which *horizontal* direction a bowed rope should lean. Once a short span is forced to carry a large amount of excess length, a pure vertical catenary may not even be the only near-equilibrium shape available; there's a whole family of similarly-valid bowed shapes at different azimuthal angles around the anchor-ROV axis, and nothing in the constraint solver provided a restoring force to keep the bow in one of them. Small numerical asymmetries (Gauss-Seidel's directional sweep bias, exact seed tie-breaking) were enough to nudge the system into a slow, unstable drift between these configurations, with nothing to arrest it.

## The fix

Added a new pass in `tms.gd`'s `_simulate_rope()`: each of the `ROPE_CONSTRAINT_ITERATIONS` iterations, every free point's position is decomposed relative to the anchor→end line into an in-plane component and an out-of-plane ("azimuthal") component. The "plane" is defined by the line direction and the *net external force* direction (gravity + current combined, the same `acceleration` vector already driving the Verlet step) — not just pure vertical — so a current billowing the rope sideways correctly redefines which plane it should settle into, rather than fighting it. The azimuthal component is pulled back toward zero by `ROPE_AZIMUTHAL_DAMPING` each iteration, giving the system exactly one stable "which way it leans" answer instead of an unconstrained family of them.

**Tuning** (empirical, via `DebugRopeTest`, not guessed):
- Started at 0.6 (matching `ROPE_SMOOTHING_FACTOR`'s own magnitude). Fixed the flapping cleanly almost everywhere, but left one combination (6.4m span, moderate current) settled at a stable ~20.1° kink — just over the existing 20° safety line.
- Tried 0.35 (weaker), expecting a gentler pull to help. It was dramatically **worse** — a stable ~178° fold (the chain doubled back on itself). This proved the fix needs to be strong, not soft: too little restoring force leaves the solver free to settle into a badly-kinked local shape instead of a smooth one.
- Landed on **0.8** (still short of a full, instantaneous 1.0 snap, leaving the distance/smoothing passes some room to negotiate). Resolved the moderate-current short-span case cleanly (14.6–15.2°, stable, zero kinks over 20°) without reopening the flapping.

## Jitter-metric bug fixed (separately requested)

`scripts/_debug_rope_test.gd`'s `max_point_jitter` had always reported `0.0000`, even during the 1.5m swing proven via point dumps. Root cause: `_prev_points = points` was a bare assignment — `points` is a live reference into `tms.gd`'s own `_rope_points` (via `_tms.get()`), and Godot's `PackedVector3Array` copy-on-write does **not** trigger on per-element mutation (`_rope_points[i] = ...`), only on full reassignment. So `_prev_points` was silently aliased to the same live buffer and ended up comparing the current data against itself. Fixed with `_prev_points = points.duplicate()`, which forces a true independent snapshot. Verified: the metric now reports real, sensible values (e.g. large transient jitter during the initial settling window, near-zero once genuinely stable) instead of always reading zero.

## Verification results

**1. Short-span (6.4m), high-relative-slack, point-dump over 20s+ (the exact scenario that showed the 1.5m swing):**
Point p[9] now holds essentially the same position (within a few cm) from t=1s through t=20s. `max_vertical_sag` locked into a stable ~1.09–1.11m range (was swinging 0.12–1.14m before). Confirmed at max, moderate, and weak current.

**2. Long-span (25m), low-relative-slack — must still be rock-solid:**
Verified over a full 25-second window: `max_vertical_sag` and lateral deviation stayed bit-exact unchanged the entire time, at all three current levels. **Bonus**: this also resolved a previously-documented, separate limitation ("sag settles measurably short of target and gently fluctuates rather than sitting static") — that fluctuation was evidently the same root cause manifesting more mildly at low relative slack. Sag is now genuinely static, not just "close enough."

**3. Zigzag/kink-angle safety across weak/moderate/max current:**
Long span: kink angle holds at exactly 10.4° at all three current levels, matching the historical safe baseline, zero exceedances.
Short span: max current and moderate current are fully clean (14.6–15.2°, zero exceedances over 20s). Weak current settles into a **stable** ~20.0–20.2° single-point reading — technically just over the line, disclosed honestly below rather than glossed over.

**4. Reseed-based reaction-speed fix (previous session) unaffected:**
`time_to_visible_sag` still measures 0.30s at zero current on the 25m span, matching the pre-existing baseline (0.30–0.40s range) exactly — the azimuthal pass doesn't interfere with it.

**Zero-slack/taut regression:** still renders as a perfectly flat line — zero sag, zero kink, zero jitter, unaffected.

## Honest disclosure: one residual limitation

Even at 0.8, the 6.4m-span/high-relative-slack scenario can still settle into an isolated kink reading a hair over 20° (20.0–20.6°, stable, never growing) at *some* current levels — weak current specifically, in the same way moderate current did at the earlier 0.6 value. This is **not new** — ablation-tested by temporarily forcing the damping to 0.0 and confirming the *exact same* scenario collapses into a severe, permanent ~178° fold without this fix at all. So 0.8 takes this specific hard case from "catastrophic, unstable fold" to "stable, mild, right at the boundary" — a dramatic net improvement, just not a mathematically perfect one for every current level at this one specific short-span geometry.

Chasing full margin here as well would mean reopening the `ROPE_KINK_TRIGGER_FRACTION` trade-off the previous session already investigated and found to be a hard, unresolved balance between short-span and long-span behavior (loosening it fixes short spans but breaks long ones, or vice versa). Rather than guess further at that separate, already-documented trade-off, this is left as a known, minor, disclosed limitation — the core reported bug (visible flapping) is resolved.

## Files changed

- `scripts/tms.gd` — new azimuthal restoring pass in `_simulate_rope()`, `ROPE_AZIMUTHAL_DAMPING` constant with full tuning history in its own comment.
- `scripts/_debug_rope_test.gd` — jitter-metric copy-on-write fix (`.duplicate()`).

## What still needs live testing to fully confirm

1. **Visual confirmation that the flapping is actually gone** on the pilot's own machine — this was verified numerically/quantitatively (point-position stability) in this headless sandbox, not visually.
2. **The residual short-span/weak-current kink reading** — 20.0–20.2° is close enough to the safety line that it's worth a pilot's own eyes on whether it's perceptible in practice, even though it's stable rather than actively kinking.
