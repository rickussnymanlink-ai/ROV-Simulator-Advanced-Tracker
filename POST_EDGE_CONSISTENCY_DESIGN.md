# Post Edge-Consistency Design

Design-only document. Read-only follow-up to the Part B scope finding
(2026-08-08, `TETHER_INVESTIGATION_LOG.md`): extending `is_plate_like`'s
own edge-consistency refinement to post-shaped members requires
modifying `_first_crossing_in_segment` and/or
`_closest_point_on_box_boundary_3d`, which are shared code called by
BOTH `_find_via_points` (DEFAULT) and `find_taut_via_points_sag_aware`
(NEW_SOLVER). No implementation exists yet. This document specifies
what a future implementation task should build, precisely enough that
no further design work should be needed first — only the explicit
authorization named in Step 4 below.

## Step 1 — What the plate logic actually solves, in its own terms

**Plain-language problem statement:** `_closest_point_on_box_boundary_3d`
is called whenever a rope point has ended up genuinely inside a
collision box and needs to be pushed back out to the nearest surface.
For most shapes, "nearest surface" is unambiguous — compare the three
axis margins, push out along whichever is smallest. But a wide, thin
PLATE (3.5 x 0.3 x 3.5m) has a failure mode the naive nearest-margin
rule doesn't handle well: near one of the plate's own corners, a rope
point can be almost EQUALLY close to either of the two long edges (its
X-margin and Z-margin nearly tied). Two adjacent rope points straddling
that same corner — each with a hair's difference in local position —
can each independently pick a DIFFERENT edge to escape toward, even
though both are being corrected against the exact same box in the same
frame. This was confirmed via a live repro (quoted from the code's own
comment): `[EASED_PASS_DEBUG]` showed segment 20 correcting steadily
along Z while adjacent segment 21 corrected steadily along X, neither
ever converging toward the other — a persistent, non-oscillating
disagreement between two points that should be routing around the same
corner the same way. Visually, this looks like the rope splitting or
twisting near the corner instead of cleanly wrapping around one side.

**The fix, precisely:** instead of letting each point decide
independently from its own local margins, every point/segment touching
the same member in the same frame is handed the SAME externally-supplied
direction — `path_direction_local`, the tether's own overall anchor→end
vector transformed into that member's local space (computed once per
member per frame, not per point). The tie-break becomes: "whichever wide
axis the tether travels LESS along is the one that actually separates
the rope from the obstacle" (moving mostly ALONG an axis doesn't create
separation; moving ACROSS one does). Because every point/segment gets
the identical direction vector, they all compute the identical
`chosen_wide_axis` — closing the disagreement at its source rather than
patching the symptom frame by frame.

**The plate's own geometric structure this all depends on:** exactly
ONE thin axis (`thin_axis`, the plate's short dimension) and exactly
TWO wide axes (`wide_axis_a`/`wide_axis_b`, its two long dimensions).
The full branch is built around a three-way outcome for any given
point: (a) escape via the full wide-axis edge (`full_edge_point`,
computed against the *chosen* wide axis only), (b) escape straight out
through the flat thin face when the point is too centered relative to
both wide axes to meaningfully prefer an edge (`fallback_point`,
computed against `thin_axis`), or (c) a smooth interpolated blend
between the two near the threshold, routed through the box's own real
geometric corner (`corner_point`) specifically so every interpolated
point along the blend stays genuinely ON the box's surface — the
function's whole contract, since callers include the "true last word"
hard safety pass. All three outcomes, and the whole edge/thin-face
DISTINCTION they're built around, exist because a plate has two
geometrically different KINDS of surface (a large flat face vs. a long
thin edge) that a point might reasonably need to escape through
depending on where it sits.

## Step 2 — What transfers to a post, and what doesn't

Posts are 0.3 x 4.0 x 0.3m: two SHORT cross-section dimensions (X, Z,
both ≈0.15m half-extent) and one LONG dimension (Y, ≈2.0m half-extent)
— the *opposite* proportions from a plate (one thin + two wide). A post
has no meaningfully "wide" face at all; its four side faces (each
0.3m x 4.0m) are all roughly the same kind of surface, none dominant
over another the way a plate's 3.5m face dwarfs its 0.3m thickness.

**Does the same instability occur?** Yes — and by direct geometric
reasoning it is MORE pervasive for a post than for a plate, not less.
A plate's ambiguous zone is confined to four small corner regions of
one flat face. A post's own two short axes (X and Z) are the ones
directly comparable to each other (both are "thin" by the plate-classi-
fier's own aspect-ratio test) — meaning the X-margin-vs-Z-margin
ambiguity that produces inconsistent escape-axis choices exists
whenever the rope approaches at anything near a diagonal angle to the
post's square cross-section, which can happen at ANY height along the
post's full 4m length, not just at isolated corners. Two rope points a
few centimeters apart along the post's own length, approaching at a
near-45° angle, can independently pick "escape via X" vs "escape via Z"
exactly the way the plate's own two adjacent segments did.

**The natural post-shaped equivalent of "which edge is closer":**
"which of the post's own two cross-section axes (X or Z — call them
`cross_axis_a`/`cross_axis_b`, the post's own short pair, playing the
role the plate's `wide_axis_a`/`wide_axis_b` play) has the tether
traveling LESS along it" — the exact same path-direction reasoning the
plate fix already uses, just applied to the post's short-axis pair
instead of the plate's long-axis pair. This is a real, direct transfer
of the underlying MECHANISM (shared per-member direction, not per-point
margin), not a coincidental resemblance.

**What does NOT transfer, found adversarially per this task's own
instruction:** a post has real, meaningful END CAPS (top and bottom, at
Y = ±half_extent.y) that a plate's classification never has to consider
at all — a plate is always oriented with its thin axis as the vertical
short dimension, so the plate branch only ever uses that axis as the
"centered fallback" direction, never as a genuine third contending
escape face. A post's long axis (Y) is a real, independent third
candidate: a rope point can be closest to a SIDE face, or genuinely
closest to the TOP/BOTTOM cap, or — at one of a post's eight actual 3D
corners (where a vertical edge meets a cap) — ambiguous between a side
face and a cap in exactly the same "tied margins, tiny position
difference decides" way the plate's own corners are ambiguous between
two wide edges. A naive port of the plate logic (treating X/Z as the
only two contenders, always) would silently mishandle any rope point
genuinely closest to a post's own cap — a failure mode with no plate
analog, and one a shallow port would miss entirely by only ever
comparing the two short axes and never considering the long one.

## Step 3 — Concrete design proposal

**Shared branch vs. separate branch: SEPARATE, parallel branch. Not a
generalized `is_edge_routing_needed` flag that both shapes flow
through.** Reasoning: the plate branch's own three-way edge/thin-face/
corner-blend structure exists specifically to smooth a transition
between two geometrically DIFFERENT kinds of surface (wide edge vs.
flat face) that has no analog for a post, whose four side faces are all
the same kind of feature. Forcing posts through the plate's own
machinery would require either fabricating a fake "thin_axis" for a
shape that has two short axes, not one, or threading new conditional
forks through the working plate branch's own body to special-case post
geometry — both raise real regression risk to the plate logic that
currently works correctly. A new, independent `is_post_like` branch,
never `true` simultaneously with `is_plate_like`, leaves the existing
plate branch byte-for-byte untouched — this is the point of Step 3's
own regression-risk instruction, addressed by construction rather than
by care during implementation.

**The precise geometric rule** (post branch, parallel to the existing
`if is_plate_like:` branch):

1. A per-member `long_axis` value is needed — NOT the existing
   `thin_axis` (which, for a post, already picks one of the two SHORT
   axes via the existing aspect-ratio classifier, the wrong axis for
   this purpose). `long_axis = argmax(half_extents.x, half_extents.y,
   half_extents.z)`. Computed once per member (same caching pattern
   `is_plate_like`/`thin_axis` already use in `_wrap_members`), not
   per-frame.
2. The other two axes are the post's own cross-section pair:
   `cross_axis_a = (long_axis + 1) % 3`, `cross_axis_b = (long_axis + 2)
   % 3` — directly mirroring how `wide_axis_a`/`wide_axis_b` are derived
   from `thin_axis` today, just with the roles of "the odd one out" and
   "the comparable pair" swapped (post: long axis is the odd one out,
   short pair is compared; plate: thin axis is the odd one out, wide
   pair is compared).
3. Determine which axes are genuinely "in contention" this call — i.e.
   close enough to the smallest margin to matter, not just the single
   smallest by an arbitrary amount. Three real cases, not two:
   - Only one axis is clearly smallest (no other axis close): use it
     directly, no tie-break needed — this already matches today's
     existing non-ambiguous behavior and must not change.
   - `cross_axis_a` and `cross_axis_b` are both close (the post's own
     direct analog of the plate's corner case): apply the SAME
     path-direction tie-break the plate branch already uses —
     `chosen_axis = cross_axis_a if absf(path_by_axis[cross_axis_a]) <=
     absf(path_by_axis[cross_axis_b]) else cross_axis_b`.
   - `long_axis` is ALSO close to the smallest margin (the post's own
     new case, no plate analog) — meaning the point is genuinely near
     an end cap or one of its eight real corners: extend the same
     tie-break to whichever SET of axes is actually contending (two or
     three), by argmin of `absf(path_by_axis[axis])` over that set,
     not a hardcoded binary comparison. This generalizes the plate
     branch's own binary `chosen_wide_axis` selection to an argmin over
     a variable-size contending set — the natural generalization, not a
     new mechanism.
   - Fall back to the plate branch's own existing "reinforce whichever
     axis the point is already off-center in" rule (using margin/extent
     fractions instead of path direction) when `path_direction_local ==
     Vector3.ZERO`, for consistency with the already-established
     fallback convention — same reasoning, applied over the same
     contending set.
**UPDATE (2026-08-08, Stage 10 tracer instrumentation, `LEG_TRACE_
TRACKER_SPEC.md`'s own Stage 10 section / `TETHER_INVESTIGATION_LOG.md`'s
OPEN ITEM #6) — item 3's own "close enough to the smallest margin to
matter" premise was tested directly and does not match what actually
causes contention, and the plate mechanism this section proposes reusing
verbatim has a real, measured bug that would carry straight into the
post branch if copied as-is.**

- Empirically, MARGIN closeness was never the trigger for the plate
  branch's own real instability: in a live-diagonal-approach headless
  repro, margins stayed 1.18-1.39m apart (nowhere close) throughout an
  episode where `chosen_wide_axis` still flipped on 823/1516 logged
  frames (54%) in both routers. The actual trigger was a PATH-DIRECTION
  tie (`abs(path_along_wide_axis_a - path_along_wide_axis_b)` at the
  solver's own floating-point noise floor, empirically ~1e-6 in that
  data) — i.e. exactly the tie-break formula this section's own item 3
  already proposes reusing verbatim for posts
  (`absf(path_by_axis[axis])`, smaller wins). **That formula has zero
  deadband against noise-level ties in its existing, shipped plate
  usage.** Reusing it unchanged for the post branch's own `cross_axis_a`/
  `cross_axis_b` tie-break (and the new argmin-over-a-variable-set
  extension in the third bullet above) would inherit the identical
  failure mode: a post whose escape path sits near a genuine diagonal
  between its own two cross-axes would flip its chosen escape face every
  physics frame, on noise, exactly like the plate does today.
- This means "genuinely in contention" (item 3's own opening question)
  should be defined on PATH-DIRECTION closeness
  (`abs(path_by_axis[axis_a] - path_by_axis[axis_b])` below some real
  margin), not margin closeness — and, more importantly, whatever value
  is chosen needs to function as a HYSTERESIS DEADBAND (retain the
  previous frame's chosen axis unless the new frame's difference exceeds
  it), not a one-shot classification computed fresh every call the way
  item 3 currently describes it. A stateless "which axes are close
  enough" check, however the threshold is chosen, cannot fix noise-level
  flicker on its own — the plate's own current code already IS such a
  stateless check (implicitly, via unconditional `<=`), which is exactly
  what produces the 54% flip rate.
- No concrete deadband value is validated yet — this session's ~1e-6
  noise floor characterizes the PLATE's own solver/geometry, not a
  proven-correct universal constant, and posts were never tested
  directly (this update reports on plate evidence only, per Stage 10's
  own diagnostic-only scope — no post-shaped repro was run). Before
  implementing either the plate fix (OPEN ITEM #6) or this post design,
  both need a real deadband value chosen and validated against a
  synthetic near-tie repro for that specific shape, not assumed to
  transfer from one to the other untested.

4. Push the point to the face of the chosen axis directly (a single
   clamp to that axis's own half-extent, sign-matched to the point's
   own side) — return immediately. **No corner-blend, no threshold
   interpolation, no `corner_point` routing is needed for posts.** This
   is a genuine simplification versus the plate branch, not a shortcut:
   the plate's blend machinery exists ONLY to smooth a transition
   between two different surface types (edge vs. face); a post has no
   such transition to smooth, since every face it might escape through
   is the same kind of feature. Forcing a blend zone into the post
   branch would be manufacturing complexity the geometry doesn't need.

**What's reused vs. new:**
- Reused directly, unchanged: `path_direction_local` (already threaded
  through every live call site per the plate fix's own comment — every
  caller on the correction path already supplies it), the exact
  tie-break FORMULA (`absf(path_by_axis[axis])`, smaller wins), the
  "reinforce existing off-center lean" no-direction fallback rule, and
  the per-member caching pattern `_wrap_members` already uses for
  `is_plate_like`/`thin_axis`.
- New: `long_axis` (argmax of half-extents, computed and cached per
  member alongside the existing fields), the `is_post_like` boolean
  itself (a new classification alongside — not replacing —
  `is_plate_like`; likely also an aspect-ratio test, but the INVERSE
  condition: one axis meaningfully LARGER than the other two, rather
  than one meaningfully smaller), and the variable-size argmin-over-
  contending-set generalization of the tie-break (a real but small
  generalization of existing binary-choice code, not new machinery).

**Regression risk to the existing, working plate logic:** none, IF
implemented as specified — a fully separate branch behind a new,
independent flag that the plate branch never sees or shares state with.
The only real risk vector is if `is_post_like`'s own classification
logic is added by editing the SAME code block that currently computes
`is_plate_like`/`thin_axis` (`tms.gd` ~line 1571-1592, per the earlier
Part B scope investigation) — a future implementation should add
`is_post_like`/`long_axis` as new fields computed in that same
per-member setup pass, appended alongside the existing computation, not
by modifying the existing `is_plate_like`/`thin_axis` lines themselves.
Confirming this in code review would be the concrete regression check
for a future implementation task: `git diff` on that block should show
pure ADDITIONS, zero changed lines within the existing `is_plate_like`
computation itself.

## Step 4 — Authorization language required for implementation

Implementing this design means modifying `_closest_point_on_box_
boundary_3d` (to add the new `is_post_like` branch) and very likely
`_compute_exit_point_3d`/`_first_crossing_in_segment`/the per-member
classification block that computes `is_plate_like`/`thin_axis` today
(to add and thread through `is_post_like`/`long_axis`). **All of these
are shared code, reached by both `_find_via_points` (DEFAULT) and
`find_taut_via_points_sag_aware` (NEW_SOLVER)** — confirmed by direct
call-graph tracing in the Part B scope investigation this document
follows on from (2026-08-08 log entry). Per this branch's own standing
rule, a future task authorizing implementation of this design must name
these functions specifically —
`_closest_point_on_box_boundary_3d`, `_compute_exit_point_3d`,
`_first_crossing_in_segment`, and the per-member classification block —
not merely reference "the post fix" or "this design doc" generally.
General authorization to "implement `POST_EDGE_CONSISTENCY_DESIGN.md`"
is NOT sufficient on its own under that standing rule; the functions
must be named.

## Summary for a future implementation task

- Add `is_post_like` (new field, new classification, computed
  alongside — not replacing — `is_plate_like`) and `long_axis` (argmax
  of half-extents) to the per-member setup block.
- Add a new, separate `if is_post_like:` branch in
  `_closest_point_on_box_boundary_3d`, parallel to (never nested inside,
  never sharing a code path with) the existing `if is_plate_like:`
  branch.
- Post branch logic: identify the contending axis set (1, 2, or 3 axes
  depending on how close their margins are), tie-break via
  `path_direction_local` generalized to argmin over that set (or the
  existing off-center-lean fallback when no direction is supplied), then
  a single direct clamp to the winning axis — no blend, no corner
  routing, no threshold interpolation.
- Zero changes to the existing `is_plate_like` branch's own code.
- Verification for a future task: five-pass, same standard as any
  shared-code change on this branch, PLUS the specific `git diff`
  check above confirming the existing plate classification lines are
  unchanged (additions only).
