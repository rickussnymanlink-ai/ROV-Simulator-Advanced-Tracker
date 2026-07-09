# Overnight tether/rope quality pass — summary

Full pass on the tether/rope system per the 5-point brief. No live controller testing was available, so everything below was verified with the existing headless diagnostics (`DebugTetherTest`, `DebugRopeTest`) plus targeted extensions to them, and with code-level review. Core tether mechanics (pay-out max 300m, winch force, docking proximity logic) were **not** changed — this pass was smoothness/visibility/robustness only.

## 1. Spring-loading bug (tether_length_meters auto-shrink)

**Could not reproduce**, again. Prior investigation (previous session) already showed the reel-in/pay-out writes to `tether_length_meters` are correctly gated behind `Input.is_action_pressed()` and that flying toward the anchor with neither control held leaves the value untouched. This session went further and **hardened against the leading theory anyway**, since the report was specific enough not to dismiss outright:

- **Root cause investigated further**: `tether_reel_in`/`tether_pay_out` are bound to `InputEventJoypadButton` (L2/R2), and this project's controller has no recognized SDL gamepad mapping (see `gamepad_calibration.gd`). Godot's InputMap `deadzone` field only filters analog *axis* events — a joypad *button* event is inherently binary, so any hardware-level chatter right at an unmapped trigger's digital threshold would reach `Input.is_action_pressed()` completely unfiltered, with no debounce anywhere in the pipeline. This is a plausible mechanism for a brief, spurious 1–2 frame "pressed" blip that a human wouldn't perceive as a real press.
- **Fix**: added `TETHER_INPUT_DEBOUNCE_FRAMES = 3` in `rov_controller.gd`. Both `tether_reel_in` and `tether_pay_out` now require 3 *consecutive* physics frames of raw-pressed before they're allowed to touch `tether_length_meters`, apply the winch force, or trigger docking. 3 frames is ~50ms at 60fps — well under human reaction time, so a genuine held press is unaffected.
- **Verified two ways**:
  - New `--tether-test-debounce` mode: fires an exact 1-frame reel-in blip (confirmed `tether_length_meters` does **not** move) followed by a genuine sustained hold (confirmed it **does** reel in normally). `RESULT=PASS`.
  - Regression: winch-recovery docking timing unaffected (5.67s vs. prior 5.63s baseline — the ~40ms difference is exactly the expected 3-frame startup delay).
- **New diagnostic for if it recurs in real testing**: `--tether-debug` flag makes `rov_controller.gd` (and now `structure_selector.gd`'s menu-warp handler, the one other write site) print a `[TETHER_DEBUG]` line every single time `tether_length_meters` actually changes — cause, raw pre-debounce input state, physics frame, timestamp. Silent when nothing changes. If the bug still shows up in live play, running with this flag will show definitively whether it's a real state change (and if so, exactly which branch caused it) or a rendering/perception issue.
- **Still needs live testing**: the debounce is a defensive hardening measure, not a confirmed fix for a confirmed root cause — I still don't have a reproduction. If it recurs, `--tether-debug` output from that session is the next step.

## 2. Visual smoothness (undershoot/fluctuation)

**Investigated thoroughly, no safe improvement found — reverted to the original values.**

- Confirmed via controlled ablation (`ROPE_SMOOTHING_FACTOR` forced to 0 temporarily) that the bending/smoothing pass added in the previous session's zigzag fix is the direct cause of the sag undershoot: with it off, chain length reaches the full geometric target in under a second; with it on, it plateaus far short (e.g. ~25.2m vs. a ~26.4m target at 25m span / max current / 10m slack).
- Tried raising `ROPE_KINK_TRIGGER_FRACTION` (0.08 → 0.15, 0.25) and lowering `ROPE_SMOOTHING_FACTOR`, and raising `ROPE_CONSTRAINT_ITERATIONS` (6 → 12, no effect — confirms iterations aren't the bottleneck, consistent with the original zigzag investigation).
- **0.15 looked promising at first** (kink stayed under 20° at long spans across weak/moderate/max current) but **failed at short, close-range spans with a higher slack-to-span ratio** — representative of the final docking approach specifically: kink angle rose to 20–22.5° with up to 10 points over the line. That's exactly the "during docking approach" scenario this pass was required to verify clean, so I reverted rather than ship it.
- A single flat trigger fraction doesn't generalize across slack-to-span ratios that different; a real fix would need the trigger to scale with that ratio (or a different approach entirely), which is a genuine behavior change, not a numeric tuning pass, and too risky to land without a live tester able to catch a bad call.
- **Left at the known-safe original values** (iterations=6, smoothing=0.6, trigger=0.08) — verified zero kinks over 20° across weak/moderate/max current, 0/3/5/10/25m slack, and both a 6.4m short span and 25m long span. The undershoot/fluctuation itself is **unchanged from before this pass** — still present, still disclosed, not resolved. Full reasoning is now in a code comment on `ROPE_KINK_TRIGGER_FRACTION` in `tms.gd` for whoever picks this up next.

## 3. Tether visual thickness

**Done.** Replaced the single-pixel `PRIMITIVE_LINE_STRIP` with a proper tube mesh generated fresh each frame from the same rope point chain: each point becomes a ring of `TETHER_TUBE_SIDES` (8) vertices oriented to the local chain tangent, and consecutive rings are stitched into quads. Radius is `TETHER_TUBE_RADIUS = 0.15m` (30cm diameter) — deliberately oversized vs. a real ROV tether's actual few-cm diameter, matching the common game-dev practice of thickening cables for legibility at typical camera distances (this project's structures/spawns are placeholder-scale anyway).

Set the material's `cull_mode` to `CULL_DISABLED` as a safety net: this sandbox can't render a screenshot to visually confirm triangle winding, so this guarantees no face silently disappears from some camera angle even if the winding turns out wrong, at negligible cost for a thin, unshaded, single-color mesh.

Confirmed the underlying rope simulation is byte-for-byte unaffected (same kink angles, chain lengths as before) — this was a pure rendering-layer change on top of the existing point chain.

**Still needs live/visual testing**: I cannot render or screenshot in this sandbox, so the actual on-screen appearance (does 0.15m radius look right, does the tube read cleanly, does the winding actually face outward as intended) has not been visually confirmed. Numerically the mesh generation is correct (no NaNs, no degenerate triangles, verified via smoke test), but "looks like a real cable" is a visual judgment call that needs your eyes.

## 4. General robustness

Checked all four named scenarios plus one extra, all via new or extended diagnostics:

- **Extreme pay-out near 300m**: new `--tether-test-pay-out-cap` mode. Clamps cleanly at exactly 300.0, no overshoot. Rope visual also checked at a ~300m span — sane, bounded values, no NaN/overflow risk.
- **Rapid current direction changes**: new `--rope-test-current-flip-interval=N` mode on `DebugRopeTest`, flipping current 180° every 2s at max strength. Zero point jitter across every flip, kink angle stayed flat (~10.1–10.4°) through all of them. No instability — acceleration magnitude stays bounded regardless of direction, delta is already clamped, velocity is damped every step.
- **Structure-switch warps + active slack**: reviewed `structure_selector.gd`'s warp handler. It deliberately hard-resets `tether_length_meters` to match the new spawn distance exactly, discarding any prior slack unconditionally — this is intentional design (explained in the existing code comment: several spawn points sit beyond the 300m cap and need an exact match, not a capped pay-out), not a bug. It also wasn't covered by the new `--tether-debug` trace, so I closed that gap: it now logs `STRUCTURE_WARP` the same way `rov_controller.gd` logs the other four causes, so the trace is now complete.
- **Dead-stick winch recovery + current**: added `--tether-test-current=strength,degrees` support to `DebugTetherTest`. Tested max current (5.0) pushing directly away from the anchor the entire recovery — still docks reliably (16.07s vs. ~5.6s baseline with zero current), just proportionally slower, as expected from the winch force (8.0) vs. current (5.0) balance. No stall.
- **Noted, not changed**: `current_strength` has no enforced ceiling relative to `TETHER_WINCH_FORCE` (8.0) — an editor value set above that would make dead-stick recovery physically impossible. This is a level/scenario design consideration, not a code bug, and out of scope for a mechanics-preserving pass, so I left it and I'm just flagging it here.

## Files changed

- `scripts/rov_controller.gd` — input debounce, `--tether-debug` logging, `TETHER_MAX_METERS` already at 300 from the prior session.
- `scripts/tms.gd` — tube mesh rendering, extensive documentation of the smoothness investigation and why the trigger fraction was left alone.
- `scripts/structure_selector.gd` — `--tether-debug` logging for the warp write site.
- `scripts/_debug_tether_test.gd` — `--tether-test-debounce`, `--tether-test-pay-out-cap`, `--tether-test-current=` modes.
- `scripts/_debug_rope_test.gd` — `--rope-test-current-flip-interval=` mode.
- `CLAUDE.md` — documented all new diagnostic flags.

## What still needs live testing to fully confirm

1. **The spring-loading bug itself** — the debounce is defensive hardening against a plausible mechanism, not a confirmed fix, since it was never reproduced. If it recurs, re-run with `--tether-debug` and capture the output.
2. **Tether visual appearance** — the tube mesh's radius, look, and correct outward-facing winding have only been verified numerically, not visually (this sandbox can't render/screenshot).
3. **Sag undershoot/fluctuation** — still present, unresolved, documented as a known limitation requiring a smarter (non-flat) approach to fully fix.
