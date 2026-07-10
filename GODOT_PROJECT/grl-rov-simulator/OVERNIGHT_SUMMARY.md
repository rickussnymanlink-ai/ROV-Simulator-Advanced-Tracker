# Tether rope: long-range sag fix + deeper azimuthal-pass bugs — summary

This supersedes the previous `OVERNIGHT_SUMMARY.md` (the flapping/precession fix, which added the azimuthal restoring pass). This session was grounded in specific research provided about cable-sag physics and PBD solver failure modes, and fixes a confirmed long-range bug plus two more subtle bugs the investigation turned up along the way.

## 1. CONFIRMED BUG: long-range zero-sag — root cause and fix

**Root cause**: `max_smooth_slack` (how much excess length the visual chain is allowed to use) was derived from a **flat** `ROPE_MAX_SAG_METERS = 4.0` via the shallow-arc formula `excess ≈ 8·sag²/(3·L)`. Since the target sag was fixed regardless of span, the allowed excess **shrank as 1/L** the longer the span got — at 150m it worked out to just 0.227m of usable excess versus 60m+ of real paid-out slack. Verified live and reproduced: 150m span, 80m real slack → only ~0.7m of visible sag, growing almost imperceptibly.

**Fix**: replaced the flat constant with a span-scaling target: `target_sag = clampf(ROPE_SAG_FRACTION_OF_SPAN * direct_distance, ROPE_SAG_FLOOR_METERS, ROPE_SAG_CEILING_METERS)`, fraction=0.1, floor=4.0 (matches the old flat value, so spans ≤40m are **bit-for-bit unchanged**), ceiling=25.0 (see §2 for why 25 and not the initially-tried 15). This same `target_sag` now also drives the radial sag-ceiling clamp (previously also using the flat constant), so the length target and the physical clamp stay mutually consistent at every span, exactly as originally designed — just against a target that actually grows with distance.

## 2. Two more bugs found while verifying the full range (not in the original ask, found empirically)

Verifying "the fix" across 60/90/150/175/200/250/280m turned up two more real bugs in last session's azimuthal restoring pass — both **fit the exact pattern the XPBD research describes**: a patch that works in the tested case but has a hidden, condition-dependent failure mode elsewhere, discovered only by testing further than the original bug report covered.

**Bug A — seed direction mismatch.** The chain's initial seed shape always bowed straight down (`point.y -= ...`), but the azimuthal pass confines the chain to the plane containing gravity **and current** combined. When current dominates gravity, a straight-down seed is mostly *out* of that plane, so the azimuthal pass yanked the seeded bow back to nearly flat within ~2 seconds — landing the chain right back in the original "flat start, gravity alone can't escape the smoothing pass" trap. Confirmed via ablation (forcing azimuthal damping to 0 recovered the sag) and fixed by seeding along the actual combined force direction instead of a hardcoded down vector.

**Bug B — fixed correction strength vs. a shrinking natural signal.** Even with Bug A fixed, spans past ~175m (where `target_sag` had flattened at its ceiling of 15) still collapsed — not to zero this time, but to a **wrong, often above-the-line position** that the vertical-only sag metric doesn't register as "sag" at all (caught via raw point dumps, not the aggregate metric). Cause: once the ceiling flattens `target_sag`, `max_smooth_slack` keeps shrinking anyway (`L` keeps growing in the denominator), so the absolute excess-length budget keeps thinning past the ceiling point too — and the azimuthal pass's fixed correction strength eventually overpowers an increasingly faint natural signal. Fixed pragmatically by raising the ceiling to 25.0 (reached at 250m instead of 150m), pushing the same failure mode past this project's realistic range — re-verified clean out to 280m.

## 3. XPBD consideration (requested, genuinely considered, deferred)

The research is right that this is a known category of PBD failure, and this session found **first-hand evidence** supporting it, not just theory: the azimuthal pass (itself a patch) needed two more patches to actually work correctly outside the exact scenario it was first tuned against. That's the classic PBD pattern — ad-hoc corrections that work locally but need to keep growing to cover newly-discovered edge cases, because nothing about the formulation is stable by construction the way a compliance-based (XPBD) constraint would be.

A proper XPBD rework would mean: giving each constraint (distance, bending, the azimuthal-plane restriction, the radial clamp) an explicit compliance parameter and Lagrange-multiplier tracking, and restructuring the loop around substeps rather than "one integration + N flat correction passes." That's a genuine architecture change to `_simulate_rope()`'s core, not a tunable — and this project has no automated test suite and no visual rendering available in this sandbox, so a rewrite would invalidate a lot of hard-won empirical tuning and need the entire verification matrix rebuilt from scratch, with real risk of new failure modes a headless metric-based test might not catch. Given the scope and the amount of unplanned debugging this session already needed (two extra bugs beyond the original ask), **I'm deferring this** rather than attempting it now, per the explicit permission to do so — but flagging it as a real, evidence-backed recommendation for a dedicated future session, ideally one with live visual testing available.

## Verification results (full realistic range: 6.4m, 25m, 60m, 90m, 150m, 175m, 200m, 250m, 280m)

- **Zero-slack/taut**: perfectly flat at every distance tested (6.4m through 280m) — zero sag, zero kink, zero jitter.
- **Short/moderate span (≤25m) unaffected**: bit-for-bit identical values to the pre-fix baseline at 6.4m and 25m across all current levels — confirms the floor design works exactly as intended.
- **Sag now scales sensibly and stays stable everywhere**: e.g. 60m → 1.4–2.5m, 90m → 2.0–3.7m, 150m → 3.4–6.2m, 200m → 4.5–8.3m, 250m → 5.6–10.4m, 280m → 6.3m+ depending on current — all settling to a **stable** value (rock-solid via point dumps, not fluctuating) rather than the pre-fix near-zero collapse.
- **Kink-angle safety**: zero exceedances over 20° across every distance × current-level combination tested, except the same already-disclosed short-span/weak-current isolated blip pattern from last session (unchanged in character, not worse).
- **Precession/flapping fix still holds**: point dumps at both the original 6.4m failure case and the newly-fixed 250m/max-current case show positions frozen to within noise from t≈4–8s through t=20s.
- **Reaction-speed (reseed) fix unaffected**: `time_to_visible_sag` stays fast (0.03–2.0s) across the whole range, no regression.

## Files changed

- `scripts/tms.gd` — span-scaling `target_sag` replacing the flat sag ceiling (§1), seed direction fix (§2 Bug A), raised `ROPE_SAG_CEILING_METERS` (§2 Bug B). Full reasoning and tuning history in each constant's own comment.

## What still needs live testing to fully confirm

1. **Visual confirmation at long range** — this was verified numerically (point-position stability, proportional sag depth) in this headless sandbox, not visually. Does 25m of sag on a 250m span actually look right, not absurd, not seabed-intersecting at typical dive depths?
2. **The residual short-span/weak-current kink reading** — unchanged from last session, still worth a pilot's own eyes.
3. **The XPBD rework** — deferred, recommended for a dedicated future session.
