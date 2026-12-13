# Static equilibrium stability check (linear program)

Design specification for replacing the pallet stability check with a static
equilibrium linear program (LP). Written as a handoff for implementation.

Companion document: `TEST_PARAMETER_REDUCTION.md` (the tester rework, which
uses the module described here). Implement this document first.

> **Status (2026-12-13): implemented, steps 1–7 of section 16.** Step 8
> (benchmark) is partly done (section 13), step 9 (tester rework) belongs to
> `TEST_PARAMETER_REDUCTION.md`. The test suite of section 15 is not written;
> testing is done by the project owner. Where the code differs from the
> original plan, the sections below describe the code; section 17 lists
> those differences in one place.

---

## 1. Purpose and scope

The project currently has two stability models that disagree:

| Where | Model | Weakness |
|---|---|---|
| `optimizer/evaluator.py` (`_pallet_stability`, `_pass_down`, `_unit_ratio`) | Tilted gravity: a unit tips when its CoG projection leaves its support polygon at `atan(a/g)` | Guesses how load flows (area-share split, "one supporter = rigid column"). Ignores friction, sliding and neighbours |
| `loaderTester.py` (`_analyse_pallet`, `_Body`, restraint logic) | Its own load-path CoG + sliding + "restrained face" heuristic | A third set of assumptions, different friction values and a different acceleration spec |

Both are replaced by **one** module, `pallet_stacker/staticEquilibrium.py`. It
solves, for every box, the full rigid-body equilibrium (3 forces + 3 moments)
with friction-limited contact forces. "Does a valid set of contact forces
exist?" is a linear feasibility problem, so the answer is exact for the model,
not a heuristic.

It answers the requirements document directly (*Stack Stability*, Phase 1 and
Phase 2):

- Phase 1: "Every intermediate and final stack must remain stable under the
  acceleration, braking, and turning forces", using 2.0 / 3.0 / 2.0 m/s².
- Phase 2: "evaluate the risk of individual boxes sliding relative to their
  supporting surfaces … using the frictional forces available at each contact
  interface".

The LP covers tipping and sliding in the same solve, for single boxes,
columns, bridges and interlocked layers alike.

### What does not change

- **Loaders** (`emsLoader.py`, `emsDecoder.py`, and the others) keep their own
  cheap placement-time support check (`STABILITY_CONSTRAINT =
  "partial_base_polygon"`). The LP judges finished layouts. It is not used to
  choose candidates inside a loader.
- **`layoutAnalyzer.py`** stays purely geometric (overlap, floating, bounds,
  orientations). It only starts reading the shared contact tolerance
  (section 11).
- **Gazebo** (D15): the LP replaces the current stability calculations, not
  the Gazebo simulation, which stays available as an independent check. The
  only Gazebo change, the shared friction values, is **already done**
  (section 10.7). Nothing else in Gazebo is touched.

### Interpretation of "run the numbers after every placement"

For each pallet of a finished layout, the check replays the boxes in placement
order. After each placement it verifies the stack as it stands at that moment
(an *intermediate state*). Pallets are independent: a placement on pallet A
never changes pallet B, so the states of a pallet are that pallet's own
placements.

---

## 2. Decision summary

| # | Decision | Value | Decided by |
|---|---|---|---|
| D1 | Replace the current stability module with the LP | yes, one shared module | you |
| D2 | Check after every placement (all intermediate states) | yes | you |
| D3 | Side contacts between boxes count | always, **no toggle** | you |
| D4 | Two checks: hard check (slack LP) and a margin (max acceleration) on closed pallets | yes | you |
| D5 | Cache results | per pallet (a layout = its pallets) | you; granularity chosen |
| D6 | Side contacts carry horizontal friction only (no vertical friction) | fixed design rule | chosen, section 4.4 |
| D7 | Friction pyramid sides | 4, vertices on the load axes | chosen, section 4.5 |
| D8 | Friction coefficients | box/box 0.55, box/deck 0.65 (placeholders until measured) | you; section 11 |
| D9 | Safety factor on spec accelerations in the hard check | 1.0 | chosen, section 6.1 |
| D10 | Load cases | ±travel with max(forward, braking) = 3.0 m/s²; ±lateral 2.0 m/s² | chosen (keeps current convention) |
| D11 | Solver | HiGHS through `highspy`, one persistent warm-started model per load case | chosen, section 8 |
| D12 | Optimizer verifies stability lazily (elite candidates only) | yes, no setting | chosen, section 9 |
| D13 | Stability margin becomes an objective tier between density and CoG | yes | chosen, section 10.3 |
| D14 | Pallet edges never give lateral support | unchanged rule | earlier decision |
| D15 | Gazebo stays; its only change is reading the shared friction values (done) | yes; section 10.7 | you |
| D16 | Non-elite members are ordered by a stability-independent key | yes; makes lazy = eager exact | you; section 9.3 |
| D17 | No separate floating-box check after removing `_pallet_stability` | yes | you; section 10.2 |

---

## 3. Physical model

- **Rigid boxes**, uniform density: each box's centre of gravity (CoG) is its
  geometric centre. Real grocery boxes (liquids, mixed contents) are not
  uniform, which is a known limitation (section 14).
- **The pallet deck is fixed ground.** It moves with the vehicle. Computations
  happen in the pallet frame, where the vehicle's acceleration appears as an
  inertial (d'Alembert) force `-m·a_vehicle` on every box. Sliding of the
  pallet itself on the forks or truck bed is out of scope.
- **Quasi-static**: constant accelerations, no jerk, vibration or impact. This
  matches how the spec is written.
- **Nothing outside the boxes holds the load**: no stretch film, no lashing,
  and no support from pallet edges (an open pallet, not a container).
- **No overhang** beyond the pallet footprint (requirements: "Boxes must
  remain entirely within the horizontal boundaries of the pallet"). A box
  resting on the deck therefore contacts it with its full base.
- **Units inside the LP**: metres, kilograms, newtons. Convert from mm at
  model build time.

### 3.1 Load cases

A load case is the direction `d` of the inertial force on every box, with
magnitude `a(d)`:

| Load case | Direction | Spec acceleration `a_spec(d)` | Why |
|---|---|---|---|
| `+T` | +travel axis | max(2.0, 3.0) = 3.0 m/s² | Which pallet end faces forward on the truck is not fixed, so both travel directions must survive braking |
| `-T` | -travel axis | 3.0 m/s² | same |
| `+L` | +lateral axis | 2.0 m/s² | turning, both ways |
| `-L` | -lateral axis | 2.0 m/s² | turning, both ways |

`TRAVEL_AXIS = "x"` (pallet length, 1200 mm; forks enter from the 800 mm side).

**Gravity alone needs no separate solve.** The LP's feasible set is convex
and equilibrium is linear in the acceleration. If force solutions exist for
`+T` and `-T`, their average is a solution at zero acceleration. In the same
way, passing all four cases means passing any acceleration inside the
"diamond" they span. It does **not** cover simultaneous braking + turning
(the corner `(3.0, 2.0)`). The spec lists the cases separately, so combined
cases are not checked (section 14).

---

## 4. Contacts

Contacts are detected **once per pallet, on the final state** (all boxes
present). Boxes never move, so the contacts of an intermediate state are
exactly the final contacts among the boxes placed so far (section 8.2).

### 4.1 Contact types

| Type | Between | Patch (overlap rectangle) | Normal (force on the receiving box) |
|---|---|---|---|
| Deck | box bottom ↔ deck (box `z ≤ tol`) | full box footprint | +z |
| Bottom | box bottom ↔ top face of a lower box (`abs(top_j − z_i) ≤ tol`) | XY overlap of the two faces | +z on the upper box |
| Side | vertical faces of two boxes (`abs(face_i − face_j) ≤ tol` along X or Y) | overlap in the face plane (horizontal × vertical) | horizontal, pointing into the receiving box |

- `tol` = `SUPPORT_FLUSH_TOL_MM` (0.5 mm), the same tolerance the loaders and
  `layoutAnalyzer.py` already use (section 11 unifies the three copies). A
  side gap larger than `tol` is **no contact**. A box doesn't brace on a
  neighbour it isn't touching.
- A patch is ignored when its shorter side is below `MIN_CONTACT_SIZE_MM`
  (5 mm). Edge or sliver contacts would otherwise create near-degenerate force
  points.
- The requirements allow support height differences up to ±5 mm. If the
  loaders ever use a larger flush tolerance, contact detection uses the same
  value automatically (shared setting). Contact points are placed at the
  receiving box's bottom height.
- **Pallet edges are not contacts.** There is no side contact against the
  pallet boundary.

### 4.2 Force points

Each patch gets force points at its **4 corners**. Any force distribution over
a convex patch is equivalent to non-negative forces at its corners, which is
what lets the LP place the resultant anywhere on the patch. This is how
tipping enters the model: if the required resultant falls outside every
patch, no non-negative corner forces exist.

### 4.3 Friction (generator form)

At each force point, the force on the receiving box is a non-negative
combination of *generators*:

```
f = Σ_k β_k · (n + μ · t_k),     β_k ≥ 0
```

`n` is the unit normal and `t_k` are unit tangent directions. A positive
normal component is guaranteed (no tension, no glue). The friction magnitude
is bounded by `μ × normal` in every generator direction. Box `j` on the other
side of the contact receives `-f` at the same point (action = reaction). For
deck contacts only the box receives the force.

`μ` = `MU_BOX_ON_DECK` for deck contacts and `MU_BOX_ON_BOX` for box/box
contacts.

### 4.4 Side contacts: horizontal friction only (D6)

Side-contact generators are `n ± μ·t_h`, where `t_h` is the horizontal tangent
along the face. There is **no vertical friction component** at side faces.
Gravity must be carried by bottom and deck contacts.

Why:

1. **No invented clamping.** With vertical side friction, the LP can squeeze
   two neighbours against a box and "hang" it by friction. That is an
   arbitrary internal force the real stack does not reliably provide. Rigid
   statically indeterminate models are prone to this optimism.
2. **It costs almost nothing.** Prototype results (section 12): a 3 × 2 grid of
   4-high columns reaches 3.27 m/s² without vertical side friction and
   3.58 / 3.45 m/s² with it (about 10% more). A brick-bonded (interlocked)
   layout reaches the sliding limit of 4.41 m/s² either way.
3. **It rewards the right thing.** Without vertical side friction, columns
   pressed together tip roughly like individual columns. What ties columns
   together is interlocking (bridging boxes), which the requirements list as
   permitted and which human pickers use.

This is a fixed modelling rule, not a setting.

### 4.5 Friction pyramid sides (D7)

Bottom and deck contacts use **K = 4** tangent directions `t_k ∈ {+x, +y, −x,
−y}`, so the pyramid's vertices lie on the load axes. Every load case is
axis-aligned, so pure sliding along a load axis gets the full `μ`. Off-axis
friction demand (from torsion) is limited to at least `μ/√2`, which is
conservative. In the prototype, K = 4 and K = 8 gave identical results on the
test layouts, and K = 4 solved about 1.9× faster (151 ms vs 281 ms on a
96-box final state). `FRICTION_PYRAMID_SIDES` allows 4 or 8.

---

## 5. LP formulation

### 5.1 Equilibrium

For box `i` with mass `m_i`, centre `c_i` and largest dimension `L_i`:

```
forces:   Σ_(contacts of i) f  +  m_i · (g_vec + a·d)  =  0        (3 rows)
moments:  Σ_(contacts of i) (p − c_i) × f  /  L_i       =  0        (3 rows)

g_vec = (0, 0, −g),   d = unit load-case direction,   a = acceleration [m/s²]
```

Gravity and the inertial force act at `c_i`, so they create no moment about
`c_i`. Moment rows are divided by `L_i` so that every row is in newtons and
slacks are comparable (section 5.2). In matrix form, `A·β = b`, with the
generator weights `β ≥ 0` as variables and `b` holding `−m_i·(g_vec + a·d)` in
the force rows and 0 in the moment rows.

Sizes: 6 rows per box; 16 columns per bottom/deck contact (4 corners × 4
generators); 8 columns per side contact (4 corners × 2 generators). A 40-box
pallet is about 240 rows and 1,000–2,000 columns, which is small for HiGHS.

### 5.2 Check 1: hard check (slack LP)

Solved per load case, per intermediate state, with `a = a_spec(d) ×
STABILITY_SAFETY_FACTOR`:

```
minimize    Σ (s⁺ + s⁻)
subject to  A·β + s⁺ − s⁻ = b
            β, s⁺, s⁻ ≥ 0
```

The slack formulation is always feasible, so one solve gives both the verdict
and the diagnosis:

- **Pass**: optimum ≤ `STABILITY_SLACK_TOL × W` (W = weight of the boxes
  present, in N).
- **Normalized slack** = optimum / W. This is the share of the stack's weight
  that would need an extra, non-existent force to stay put, and it measures
  severity. Prototype example: a box whose CoG sits 50 mm beyond its
  supporter's edge gives 0.083.
- **Failing boxes**: boxes whose own rows carry slack > `STABILITY_SLACK_TOL ×
  m_i·g`. This is a diagnostic, not a unique answer, because the LP may
  distribute slack among equivalent boxes.

### 5.3 Check 2: maximum acceleration (closed pallets)

Solved per direction `d` on the final state of each pallet:

```
maximize    α
subject to  A·β + α · (m ⊗ d) = b_gravity       (m ⊗ d: m_i·d in box i's force rows)
            β ≥ 0,   0 ≤ α ≤ α_guard
```

- `a_max(d)` = α* in m/s². This is the largest constant acceleration in
  direction `d` the stack survives without tipping or sliding.
- **Unstable at rest → `a_max = 0` in every direction.** The feasible
  accelerations of one direction form an interval, and that interval does not
  always contain 0: a stack that falls at rest can still be held by a push in
  one direction (the overhang fixture of 15.1 survives braking toward its
  supporter up to 4.41 m/s²). The implementation therefore first solves the
  model with α fixed to 0; if that is infeasible, all four `a_max` are 0.
  Otherwise the maximum is the top of an interval that contains 0. Check 1
  has already failed in that case.
- **Margin(d)** = `a_max(d) / a_spec(d)`, using the spec without the safety
  factor, so 1.00 means "exactly the spec".
- **Pallet margin** = min over the four directions. **Layout margin** = min
  over pallets (the weakest pallet).
- Reported in m/s², e.g. "travel 4.41 m/s² (margin 1.47), lateral 3.27 m/s²
  (margin 1.64)".
- `a_max` is physically bounded. All horizontal inertia must leave through
  deck friction (pallet edges don't help), so `a_max ≤ MU_BOX_ON_DECK × g`.
  `α_guard` is an internal sanity bound of `2·g·max(1, MU_BOX_ON_DECK)`, so it
  stays above the physical bound for any μ. Reaching it raises an error
  because it means a modelling bug, so it is not a user setting.
- "Closed" in practice: the optimizer's layouts are complete when evaluated,
  so every pallet, including the residual last one, is closed. The tester
  likewise evaluates finished loader output.

---

## 6. The two checks in use

### 6.1 Hard check

- Runs on **every intermediate state** of every pallet, under all four load
  cases.
- `STABILITY_SAFETY_FACTOR = 1.0`. Conservatism is already built into the
  model: no vertical side friction, an inscribed friction pyramid, a
  conservative μ, and no stretch film or edge support. The spec values
  themselves are design estimates, so raise the factor only after Gazebo
  validation or measured friction data.
- Loop order is state-major: for state k, solve `+T`, `-T`, `+L`, `-L` (travel
  first, since braking is usually critical). Then move to k+1.
- **Early exit** (stop at the first failing state) is a function argument, not
  a setting. The optimizer uses it in `"spec"` gate mode. The tester and
  `"baseline"` gate mode use full replay for complete diagnostics.

### 6.2 Margin

- Final state only: one rest check plus one LP per load case, per pallet
  (section 5.3).
- Computed for every pallet that passes the hard check. Pallets that fail get
  their margin computed too (it shows how far off they are), but only in full
  mode.

---

## 7. Result record

`check_pallet(...)` returns an immutable record, `PalletStability`:

| Field | Type | Meaning |
|---|---|---|
| `stable` | bool | Every checked state passed every load case |
| `states_checked` | int | Number of intermediate states solved |
| `first_failure` | `(state, load_case)` or None | Placement index (0-based, within the pallet) and load case of the first failure |
| `failing_boxes` | tuple[int, ...] | Placement indices of boxes needing slack in any failing state (full mode) or in the first failing state (early exit) |
| `worst_slack` | float | Largest normalized slack over the **failing** states; 0.0 when the pallet is stable |
| `a_max` | tuple of 4 floats in `LOAD_CASES` order (`+T, -T, +L, -L`), m/s², or None | Check 2 results (a tuple, not a dict, so the record stays hashable); `a_max_of(case)` reads one |
| `margin` | float or None | min over d of `a_max(d)/a_spec(d)` |
| `mode` | `"full"` or `"early_exit"` | `"early_exit"` only for a pallet that failed in early-exit mode; a pass is always `"full"` |

**Determinism.** HiGHS runs single-threaded (`threads = 1`, presolve off,
simplex, fixed random seed). The LP is always built from the **rounded**
items of the cache key (section 12), and values are rounded before leaving
the module: `a_max` to 0.01 m/s², normalized slack to 1e-6, margin to 1e-4.
A cached and a fresh result are therefore identical, which keeps the
equality check in `loaderOptimizer.py` (`load_boxes`, the replay check)
valid. That replay check evaluates the replayed layout in full mode and
compares it with `best.metrics`, which is verified in full before the
comparison (see 10.4).

**`Metrics` (evaluator)** carries, besides the fields listed in 10.2,
`stability_mode`: `"none"` (unverified), `"early_exit"` (some pallet failed
in early-exit mode) or `"full"`. A layout that passes in early-exit mode
reports `"full"`, because every state was solved.

---

## 8. Running after every placement: incremental replay

A naive replay solves a fresh LP for every state and load case: k states × 4
cases per pallet, each one larger than the last. The prototype measured 1.8 s
for a 24-box pallet and 40 s for 96 boxes. The incremental scheme below gave
the same answers 2–5× faster.

### 8.1 One persistent model per load case

Per pallet, build **4 HiGHS models** (one per load case) from the final-state
contact set. Build them once and re-solve them warm for each state.

### 8.2 Activation instead of rebuilding

- Every force column belongs to one contact between boxes `i` and `j` (or `i`
  and the deck). It becomes active at state `max(i, j)`, the moment the later
  of the two boxes is placed. Before that its upper bound is 0.
- Box `k`'s six rows have right-hand side 0 until box `k` arrives. At state
  `k`, set them to box `k`'s gravity and inertial terms.
- Going from state k−1 to k:
  1. Raise the upper bound of the columns activated at k from 0 to ∞.
  2. Set box k's row bounds to its right-hand side.
  3. Re-solve. HiGHS keeps the previous basis, so this takes a few simplex
     iterations instead of a cold solve.
- Rows of absent boxes have a zero right-hand side and only zero-bounded
  columns, so they are trivially satisfied and never generate slack.

### 8.3 Check 2 reuse

**As built:** check 2 uses one separate model per pallet (force columns all
active, plus the α column, no slacks). It is solved once with α fixed to 0
(rest check, section 5.3) and then once per load case; between load cases
only α's coefficients are changed (`changeCoeff`), so every solve after the
first starts warm from the previous basis. Reusing the four replay models
instead (fix the slacks to 0, add the α column, switch the objective) remains
a possible optimization (section 13).

### 8.4 Dependency

`highspy` (HiGHS Python API; `pip install highspy`, version 1.16.1 current at
time of writing and installed in the project's `.venv`). `scipy.optimize.linprog` uses the same solver but cannot
warm-start, so it is fine for the cold reference implementation used in the
tests, not for the replay.

---

## 9. Optimizer: lazy verification

### 9.1 Why it is needed

Measured in the prototype: a realistic 36-box passing pallet takes about
**1.4 s** for a full incremental replay over 4 load cases. A 120-box order (3
pallets) costs roughly 4 s per layout per worker. The BRKGA scores 80 new
chromosomes per generation (population 100, 20 elite), so verifying every one
would cost about 320 CPU-seconds per generation. That would exhaust
`TIME_LIMIT_S = 1800` within a handful of generations.

### 9.2 How it works

1. `evaluate()` (`optimizer/evaluator.py`) computes geometry, pallet count,
   density and CoG as today. These are cheap. Stability is left
   **unverified**.
2. `ranking_key()` ranks unverified solutions **as if they pass** (an
   optimistic bound).
3. After each scored batch:
   - BRKGA (`brkga.py`, generation loop): take candidates in ranking order and
     verify the unverified ones among the top `n_elite`, in parallel through
     the existing worker pool. Re-rank (failures drop behind all passing
     solutions) and repeat until the top `n_elite` are all verified. With
     island BRKGA, do this per island elite. Then reorder the non-elite part
     of each population by the stability-independent key (section 9.3).
   - Rule sweep (`ruleSweep.py`): verify in ranking order until the top
     `max(BRKGA_SEED_CONFIGS, SWEEP_REPORT_TOP)` are verified.
4. The best-so-far solution and the stall-window stopping criterion use
   verified solutions only. The baseline (plain emsLoader layout) and the
   final result are always verified, in full mode.

### 9.3 Why it is safe

- Only the elite set's ranking matters in this BRKGA. Non-elite parents are
  drawn uniformly at random (`brkga.py`: `rng.choice(non_elite)`), and mutants
  are random, so *whether* a solution is non-elite does not depend on
  verification.
- **Non-elite order (D16).** Its *position* in the non-elite list does depend
  on verification, and two places use that position:
  1. `_breed` draws the second parent with `rng.choice(non_elite)`, where
     `non_elite = population[n_elite:]` is sorted by ranking key. Eager
     verification sorts failing non-elite solutions to the back; lazy
     verification ranks them as passing, so they sit higher. The same RNG
     draw then returns a different chromosome and the runs diverge.
  2. `_migrate` (island BRKGA) replaces the last `migrants` members of the
     target island, which also depends on that order.

  Therefore the non-elite part of every population is sorted by the
  **optimistic key** (`Trial.order_key`: the ranking key computed as if
  stability passes, the same key unverified solutions get), in both lazy and
  eager mode. The migration cut uses the same order. The elite part keeps its
  full ranking key. The ladder's `SHAKE` step (`rng.choice(elite)`) and the
  island-best selection use only the elite or the best member and need no
  change.

  **Ties (as built).** Both sorts are stable sorts over the **merge order**
  (kept members first, then the new ones in creation order), and the elite
  sort is always redone from the merge order after each verification round,
  never from the previous sorted list. The merge order is the same in lazy
  and eager mode, so equal keys end up in the same positions in both. This
  replaces the gene-list tie-break of the original plan and keeps the old
  rule "with equal keys the older member stays ahead". Why the elite then
  matches: an unverified member outside the elite has (optimistic key, merge
  position) behind every elite member, and its true key is never better than
  its optimistic key, so it is behind them in the eager order too.
  Implemented in `brkga._ranked`.
- The returned solution is always verified.
- **Acceptance test:** with a fixed seed and a few generations, lazy and eager
  verification (eager is a test-only function argument:
  `loaderOptimizer.load_boxes(boxes, eager_verification=True)`) must produce
  the same elite sets and the same best solution. Under gate `off` nothing is
  verified during the search, eager or not.

### 9.4 As built

- `brkga.Scored` has two more properties: `order_key` and `verified`
  (False while `key` is the optimistic bound). `run_brkga(..., verify=...)`
  takes a callback `(chromosomes, scores) -> verified scores`; None means no
  lazy verification (gate `off`).
- `ruleSweep.run_rule_sweep(..., verify=..., verify_top=...)` verifies in
  ranking order until the top `verify_top` trials are verified.
- `loaderOptimizer`: a task is `(config index, steering keys, stability
  mode)`. Trials are first scored with mode `"none"`; `_verify_trials`
  decodes the selected trials again and scores them with the gate's mode in
  the worker pool. `OptimizerReport.verifications` counts the LP evaluations
  (included in `evaluations`).

---

## 10. Integration

### 10.1 New module: `pallet_stacker/staticEquilibrium.py`

It lives at the package level (not inside `optimizer/`) because both the
optimizer and `loaderTester.py` use it.

Public interface (as built):

- `PhysicsParams`: frozen dataclass built from `settings.py`
  (`physics_params_from_settings()`, which also validates), with
  `fingerprint()` for the cache key, `spec_acceleration(case)` and
  `direction(case)`.
- `check_pallet(items, params, *, early_exit: bool, compute_margin: bool =
  True) -> PalletStability`. `items` = the pallet's boxes **in placement
  order** as `(x, y, z, l, w, h, mass)` in mm and kg, the same tuples
  `evaluator.evaluate()` already builds.
- `LOAD_CASES`, `MODE_FULL`, `MODE_EARLY_EXIT`, `StabilityModelError`,
  `clear_cache()`, `cache_entries()`.
- Internals: `_detect_contacts` (once per pallet), `_build_structure`
  (vectorized numpy assembly of the force columns in CSC form),
  `_PalletModel.replay` (the 4 HiGHS models of check 1),
  `_PalletModel.max_accelerations` (check 2), cache helpers.

### 10.2 `optimizer/evaluator.py`

- **Remove** `_pallet_stability`, `_pass_down`, `_unit_ratio` and
  `STABILITY_UNITS`. From `EvalParams` remove `gravity_m_s2`,
  `accel_travel_m_s2`, `accel_lateral_m_s2`, `travel_axis`, `required_margin`
  and `stability_unit`, replaced by a `PhysicsParams` field.
- **No floating-box check (D17).** Besides the margins, `_pallet_stability`
  also checks that every box above the deck has a flush supporter and sets
  `geometry_ok = False` otherwise. This check is removed with the function
  and not replaced: the decoder already enforces support at placement time,
  and the LP reports an unsupported box as unstable anyway (side contacts
  carry no vertical force, D6). `geometry_ok` keeps only the bounds and
  placed-box-count checks of `evaluate()`.
- **`Metrics`**: remove `box_margin`, `box_unstable`, `tree_margin` and
  `tree_unstable`. Add `stability_verified: bool`, `unstable_boxes: int`,
  `worst_slack: float`, `a_max_travel` and `a_max_lateral` (worst pallet,
  m/s²), `stability_margin` (layout margin) and `pallet_stability:
  tuple[PalletStability, ...]`.
- **`StabilityGate` / `resolve_gate`** keep their modes:

  | Mode | Passes when | Replay mode |
  |---|---|---|
  | `spec` | no state of any pallet needs slack | early exit |
  | `baseline` | `unstable_boxes ≤ baseline` and `worst_slack ≤ baseline` | full |
  | `auto` | `spec` if the baseline passes spec, else `baseline` | as resolved |
  | `off` | always; stability reported only | full, final best only |

- **`ranking_key`**, failing solutions: `(1, extra unstable boxes, quantized
  worst_slack, …)`. The quantized slack replaces the margin shortfall (use
  resolution 1e-3).
- `format_metrics`: print `stable / N failing boxes`, the margin and `a_max`
  in m/s².
- **As built:** `evaluate(..., stability=...)` takes `"none"`,
  `"early_exit"` or `"full"` (`STABILITY_*` constants). `resolve_gate(mode,
  baseline)` no longer takes `EvalParams` and requires a baseline verified
  in full. `StabilityGate` has `max_unstable_boxes`, `max_worst_slack`,
  `verify_mode` and `verifies_during_search`. `ranking_key(...,
  ignore_stability=True)` gives the optimistic key; an unverified solution
  gets the best possible margin bucket. `Trial` has `order_key`,
  `needs_verification` and `verified`. `EvalParams` = `physics`,
  `placement_tol_mm`, the density weights and the three resolutions.

### 10.3 Objective tier for the margin (D13)

The lexicographic objective becomes:

1. pallet count (lower)
2. density score (higher, quantized by `DENSITY_RESOLUTION`)
3. **stability margin (higher, quantized by `STABILITY_MARGIN_RESOLUTION =
   0.05`)** ← new
4. CoG height (lower, quantized by `COG_RESOLUTION_MM`)
5. exact tie-breakers

The margin is the real quantity that CoG height only approximates. Like CoG,
it decides rarely, because density ties at 0.001 resolution are uncommon.
`STALL_KEY_LENGTH` goes from 6 to 7. Reverting means removing one element from
the key.

### 10.4 `loaderOptimizer.py`

- `_eval_params`: build `PhysicsParams` from `settings.py` instead of the
  `opt.GRAVITY_M_S2` / `ACCEL_*` / `TRAVEL_AXIS` / `STABILITY_*` values.
- `_gate_text` and `_gate_failure_message`: drop the `"load-tree"/"box"`
  unit text and describe the LP check instead (failing boxes, first failing
  pallet and state, worst slack).
- `_validate_settings`: validate the new settings (μ > 0, safety factor > 0,
  pyramid sides in {4, 8}, and so on).
- Lazy verification hooks (section 9).
- **As built:** the baseline is evaluated in full mode before the gate is
  resolved. Before the replay check, a best solution whose metrics are not
  full (gate `off`) is verified in full in the main process. The failure
  message names the failing boxes, the worst slack and the first failing
  pallet, placement and load case.

### 10.5 `optimizer/geometry.py`

`polygon_edges` and `axis_exit_distances` are only used by the evaluator's
old stability code. Delete them after the switch. `convex_hull`,
`point_in_convex_polygon` and `polygon_area` stay (used by `emsDecoder.py`).

### 10.6 `loaderTester.py`

Covered in `TEST_PARAMETER_REDUCTION.md`. In short, its own physics is
deleted and it calls the evaluator, which calls this module.

### 10.7 Gazebo: shared friction only (D15) — already implemented

The LP replaces the current stability calculations, not the Gazebo
simulation, which stays available as an independent check. Gazebo's only
change is that it reads the same friction values as the stability model.
**This is already implemented**; do not change any other Gazebo code
(`generateForkliftModel.py`, `forkliftTeleop.py`,
`generateForkliftGuiPlugin.py`, the `gazebo/` folder) or other `GAZEBO_*`
setting.

What was done:

- `settings.py` has a new `STABILITY PHYSICS` section holding
  `MU_BOX_ON_BOX` (now 0.55) and `MU_BOX_ON_DECK` (now 0.65) and the other
  physics settings of section 11.
- `GAZEBO_BOX_FRICTION` (0.55) is removed. Box collisions in the generated
  world use `MU_BOX_ON_BOX` (`gzSimulator._box_surface_xml`).
- The pallet's `top_deck_collision`, where boxes rest, uses `MU_BOX_ON_DECK`
  (`gzSimulator._pallet_model_xml`; it raises an error if the pallet model
  has no collision with that name). The other pallet collisions (bottom deck,
  stringers), which touch the ground and the forks, keep
  `GAZEBO_PALLET_FRICTION = 0.65`, so pallet-on-ground behaviour is
  unchanged. `GAZEBO_GROUND_FRICTION` stays Gazebo-only.
- `gzSimulator._validate_settings` checks `MU_BOX_ON_BOX` and
  `MU_BOX_ON_DECK` instead of `GAZEBO_BOX_FRICTION`.
- `loaderTester.py`'s `MU_BOX_ON_BOX` / `MU_BOX_ON_PALLET` now read
  `settings.MU_BOX_ON_BOX` / `settings.MU_BOX_ON_DECK` (no behaviour change;
  the tester rework later removes them).

Friction combination: Gazebo's default physics engine (DART) uses the
smaller coefficient of two touching surfaces. Box on box is therefore
exactly `MU_BOX_ON_BOX`, and box on deck is `min(MU_BOX_ON_BOX,
MU_BOX_ON_DECK)`, which equals `MU_BOX_ON_DECK` only as long as
`MU_BOX_ON_DECK ≤ MU_BOX_ON_BOX`.

**With the current values (0.55 / 0.65) that condition does not hold:**
Gazebo's box-on-deck friction is min(0.55, 0.65) = 0.55, while the LP uses
0.65. Gazebo is therefore slightly more pessimistic than the LP about boxes
sliding on the deck. Keep this in mind when comparing verdicts, or set
`MU_BOX_ON_DECK ≤ MU_BOX_ON_BOX`. Box-on-box friction agrees (0.55, the same
value Gazebo used before the change). Fork contact with the underside of the
top deck is min(`FORKLIFT_FORK_CONTACT_FRICTION` 0.50, 0.65) = 0.50, as
before.

Limitation: with `GAZEBO_INLINE_LOCAL_MODELS = False` the pallet is
included from `gazebo/models/euro_pallet/model.sdf` as is, with its own
hard-coded 0.65, and the shared deck friction does not apply.

### 10.8 Optional follow-up (not in scope)

`palletReplayViewer.py` could highlight `failing_boxes` at the
`first_failure` state. It is useful for debugging but not required.

---

## 11. Settings

All physical values are in **`settings.py`**, section `STABILITY PHYSICS`, so
the optimizer, the tester and the Gazebo world read one place (done). The
`GAZEBO_*` settings stay where they are (D15):

| Setting | Default | Notes |
|---|---|---|
| `GRAVITY_M_S2` | 9.81 | moved from `optimizerSettings.py` |
| `ACCEL_FORWARD_M_S2` | 2.0 | moved; requirements Phase 1 |
| `ACCEL_BRAKING_M_S2` | 3.0 | moved |
| `ACCEL_LATERAL_M_S2` | 2.0 | moved |
| `TRAVEL_AXIS` | `"x"` | moved |
| `STABILITY_SAFETY_FACTOR` | 1.0 | replaces `STABILITY_REQUIRED_MARGIN`; multiplies the spec in the hard check only |
| `MU_BOX_ON_BOX` | 0.55 | placeholder: published corrugated board values span roughly 0.3–0.6. Replace with a tilt-table measurement of real cartons (requirements: "friction coefficients … assumed to be known") |
| `MU_BOX_ON_DECK` | 0.65 | placeholder, same reason. Above `MU_BOX_ON_BOX`, so Gazebo uses 0.55 on the deck (section 10.7) |
| `SUPPORT_FLUSH_TOL_MM` | 0.5 | **single source** for the three current copies: `emsLoader.SUPPORT_FLUSH_TOL_MM`, `layoutAnalyzer.ANALYSIS_SUPPORT_FLUSH_TOL_MM`, `emsDecoder.DecoderConfig.support_flush_tol_mm` (read from emsLoader) |
| `MIN_CONTACT_SIZE_MM` | 5.0 | shorter patch side below this → no contact |
| `MIN_BOX_MASS_KG` | 0.05 | mass for a box with zero weight in an order that has weight data. Orders without any weight data keep the evaluator's volume fallback |
| `FRICTION_PYRAMID_SIDES` | 4 | 4 or 8 |
| `STABILITY_SLACK_TOL` | 1e-6 | relative; pass threshold and failing-box threshold |
| `STABILITY_CACHE_SIZE` | 20000 | pallet entries per process (LRU) |

**`optimizerSettings.py`** (done): `GRAVITY_M_S2`, `ACCEL_*`, `TRAVEL_AXIS`,
`STABILITY_REQUIRED_MARGIN` and `STABILITY_UNIT` are removed. `STABILITY_GATE`
stays, in a section now called STABILITY GATE.
`STABILITY_MARGIN_RESOLUTION = 0.05` is in the OBJECTIVE section, whose
comment block lists the new tier.

`MIN_BOX_MASS_KG` is used for the CoG metric as well as the LP (the old
evaluator used 1e-9 kg for zero-weight boxes), so the CoG of orders with
zero-weight boxes changes slightly.

There is deliberately **no** setting for side contacts (D3), vertical side
friction (D6), early exit (a function argument) or lazy verification (always
on).

---

## 12. Caching

- **Key** per pallet: `(params.fingerprint(), tuple of rounded items in
  placement order, mode, compute_margin)`, with positions and sizes rounded
  to 0.01 mm and mass to 1 g. The fingerprint covers every `PhysicsParams`
  value, so changing μ, a spec value or a tolerance can never return a stale
  result. The LP is built from the rounded items, so a hit and a fresh solve
  give identical records.
- **Layout result** = the tuple of its pallet results. A layout counts as
  cached when all of its pallets are.
- **Exact mode (as built, replaces "mode upgrade")**: a request is answered
  only by an entry of the same mode. A pass is stored under both modes (a
  pass means every state was solved). A failure is stored under its own mode
  only. The original plan let a full entry answer an early-exit request; that
  would make an early-exit result depend on what the process happened to
  have cached, and with one cache per worker, on the number of workers.
- **Scope**: one LRU per process. The optimizer's workers each keep their
  own, so the hit rate per worker is lower than one shared cache would give.
  That is accepted for v1; a shared cache would need inter-process plumbing.
- **What it saves**: duplicate chromosomes, re-evaluations (the determinism
  check, final reporting, the tester re-checking the optimizer's output) and
  identical pallets across layouts (typically the early pallets).

---

## 13. Performance plan

Prototype measurements (Python, this design, cloud container; your PC
differs):

| Case | Naive cold (`linprog` per state and case) | Incremental warm (`highspy`) |
|---|---|---|
| 24 boxes, 4 cases × 24 states | 1.76 s | 0.32 s |
| 36 boxes (passing), 4 × 36 | — | 1.39 s |
| 96 boxes (6 layers), 4 × 96 | 39.5 s | 20.9 s |
| Final state only, one LP | 41 ms (24 boxes) / 300 ms (96 boxes) | — |

Benchmark step in implementation: time `check_pallet` per pallet and the
optimizer's generations per minute on `groceryBoxesSerialGroups.json`, before
and after. Also time `check_pallet` on the pallets of
`input/standardized_set/standard_sorted_set_small/huge_set.json` (about 1,770
small boxes), which is far beyond the 96-box prototype case.

### 13.1 Measured (2026-12-13, project PC, implementation as built)

`check_pallet` in full mode with an empty cache (hard check on every state ×
4 load cases, plus the rest check and the 4 max-acceleration LPs), on the
plain emsLoader (baseline) layouts:

| File | Pallet sizes (boxes) → time per pallet |
|---|---|
| `groceryBoxesSerialGroups.json` (120 boxes, 4 pallets) | 41 → 0.44 s, 30 → 0.20 s, 30 → 0.16 s, 19 → 0.03 s |
| `cut_1_sequence_0000_to_0009.json` (263 boxes, 8 pallets) | 7 → 0.01 s, 19 → 0.06 s, 22 → 0.08 s, 28 → 0.10 s, 33 → 0.23 s, 43 → 0.66 s, 54 → 0.89 s, 57 → 0.72 s |
| `huge_set.json` (1,767 boxes, 7 pallets) | 143 → 32.7 s, 187 → 48.3 s, 209 → 86.2 s; the other 4 pallets were not measured (run stopped) |

For ordinary pallets (up to ~60 boxes) this is 3–5× faster than the
prototype numbers above. `huge_set.json` grows roughly with the square of
the box count, so one layout of that file costs several minutes of LP time;
the speed-ups below apply there.

Optimizer, 40 boxes of `groceryBoxesSerialGroups.json`, reduced settings
(population 12 or 2 islands × 10, 5 generations, 8 sweep combinations):
lazy 3.2 s vs eager 8.5 s (1 worker); islands with 3 workers lazy 3.1 s vs
eager 5.6 s. Lazy and eager returned the same best, history and sweep
ranking under every gate. Generations per minute on the full file were not
measured.

**Finding:** with the current friction values (0.55 / 0.65), every baseline
pallet of the files above fails the hard check (worst normalized slack
0.001–0.12, margins 0.22–0.98). Gate `auto` therefore resolves to
`baseline` on these orders.

If it is still too slow, apply these in order:

1. Warm check 2 (section 8.3) — partly done: check 2 is warm across load
   cases inside its own model.
2. Grow the models by adding rows and columns per state instead of
   pre-allocating everything with zero bounds. The early states then solve
   much smaller LPs.
3. Vectorized model assembly (numpy) if profiling shows Python assembly
   dominating — done: the force columns are assembled with numpy.
4. Raise `TIME_LIMIT_S`. The optimizer is allowed to run for minutes.

---

## 14. Known limitations

- **Optimistic by nature.** A rigid stack is statically indeterminate, so the
  LP finds the *most favourable* valid force distribution. This is mitigated
  by D6, D7, the conservative μ and the absence of film and edge support.
  `STABILITY_SAFETY_FACTOR` is the knob for more caution.
- **Rigid, uniform boxes**: no crushing, no load-bearing limits (the current
  assumption is durable boxes), and the CoG is at the geometric centre.
- **Quasi-static**: no jerk, vibration or impact.
- **Separate load cases**: simultaneous braking + turning is not checked.
  Adding the four diagonal corners would cover it at twice the cost.
- **Friction values** are placeholders until measured.
- **Gazebo and the LP disagree on deck friction** while `MU_BOX_ON_DECK >
  MU_BOX_ON_BOX` (section 10.7).

---

## 15. Validation

**Status:** no test file exists yet; testing is done by the project owner.
During implementation, the fixtures of 15.1 were run once (μ = 0.45, all
match: 4.41, 2.45, 3.68, 4.20 / 2.45, 3.27, brick 4.41; overhang at x = 200
gravity only slack 0.083333, at x = 100 passes), and the lazy = eager
comparison of 15.3 was run on reduced optimizer settings (section 13.1). The
property tests, the incremental = cold comparison, the cache tests and the
old-vs-new comparison have not been run.

Notes for writing the tests:

- Fixtures need `PhysicsParams` with μ = 0.45 (e.g. `dataclasses.replace(
  physics_params_from_settings(), mu_box_on_box=0.45, mu_box_on_deck=0.45)`),
  because the settings now hold 0.55 / 0.65.
- The overhang fixture's 0.083 is a **gravity-only** value; with the spec
  accelerations the same layout gives 0.159786. Use tiny accelerations
  (e.g. 1e-9) to reproduce 0.083, and expect `a_max = 0` in every direction.
- Contact-order shuffling: patch `staticEquilibrium._detect_contacts` to
  shuffle its result. Compare verdict, `worst_slack` and `a_max`;
  `failing_boxes` may differ (diagnostic, not unique).
- Cold reference: build the matrix with `_build_structure`, keep the
  columns with `activation <= k` and the rows of boxes `0..k`, and solve the
  slack LP with `scipy.optimize.linprog`.
- The cache test "early-exit failure is upgraded on a full request" becomes:
  a full request after a failing early-exit request is a miss and returns a
  full record (section 12).
- The old evaluator is in git (`HEAD:code/pallet_stacker/optimizer/evaluator.py`)
  for the old-vs-new comparison.

### 15.1 Fixtures with expected `a_max` (μ = 0.45, g = 9.81)

Coordinates in mm, mass in kg, box = `(x, y, z, l, w, h, m)`. "Closed form"
rows are textbook answers. "Prototype" rows are regression values from the
prototype of this exact formulation.

| Fixture | Expected | Source |
|---|---|---|
| Single box `(0,0,0, 400,300,600, 10)`: `a_max` X | 4.41 (sliding; tipping would be g·400/600 = 6.54) | closed form |
| same, `a_max` Y | 4.41 (sliding; tipping g·300/600 = 4.905) | closed form |
| Tall box `(0,0,0, 200,400,800, 5)`: `a_max` X | 2.45 = g·200/800 (tipping) | closed form |
| Two-box column `(0,0,0, 300,300,400, 10)` + `(0,0,400, 300,300,400, 10)`: X | 3.68 = g·300/800 (column tips as a whole) | closed form |
| The tall box from the row above + neighbour `(200,0,0, 400,400,800, 20)`: inertial force toward the neighbour | 4.20 | prototype |
| same, inertial force away from the neighbour | 2.45 (no tension: the tall box tips away alone) | prototype |
| Overhang: `(0,0,0, 300,300,300, 10)` + `(200,0,300, 300,300,300, 10)`, gravity only | fails; normalized slack 0.083 | prototype |
| same with the upper box at x = 100 | passes; slack 0 | prototype |
| 3 × 2 columns of 4 × `(400×400×300, 8 kg)` | 3.27 both axes = g·400/1200 | closed form (columns act individually under D6) |
| Brick-bonded, all boxes 800 deep (full width) and 300 high, mass 8 kg per 400 mm of length: layers 1 and 3 have boxes of length 400 at x = 0, 400, 800; layer 2 has lengths 200, 400, 400, 200 at x = 0, 200, 600, 1000 | 4.41 both axes (sliding-limited) | prototype |

### 15.2 Property tests

- **Translation**: shifting a whole pallet's boxes within the footprint
  leaves every result unchanged.
- **Mass scaling**: all masses × 2 → identical `a_max` and identical verdicts.
- **μ monotonicity**: raising either μ never lowers any `a_max`.
- **Contact order**: shuffling the contact enumeration order leaves results
  unchanged.
- **Incremental = cold**: on fixtures and on emsLoader layouts of the test
  files, the incremental replay equals the cold `linprog` reference for every
  state and case (within the rounding of section 7).

### 15.3 Integration tests

- **Cache**: second call is a hit with an identical record; a changed μ
  misses; an early-exit failure is upgraded on a full request.
- **Lazy = eager** (section 9.3). Holds exactly only with the
  stability-independent non-elite order (D16); test both the single
  population and island BRKGA (migration uses the same order).
- **Old vs new**: run the old evaluator and the new one on the emsLoader
  layouts of the test files and record which pallets change verdict.
  Differences in both directions are expected. Columns pass more often (the
  old load-tree check ignored friction and neighbours), and sliding now fails
  layouts the old check passed.

---

## 16. Implementation order

Each step is verifiable on its own:

1. **Shared settings**: move the physics values and `SUPPORT_FLUSH_TOL_MM` to
   `settings.py` and point the three tolerance copies at it. No behaviour
   change.
2. **`staticEquilibrium.py` cold core**: contacts and one-state slack LP with
   `linprog`. Fixtures 15.1 pass.
3. **Check 2** (max acceleration) and the result record.
4. **Incremental replay** with `highspy`. Equals the cold reference (15.2).
5. **Cache**.
6. **Evaluator integration** (`Metrics`, gate, ranking, the new objective
   tier). Remove the old stability code and the unused geometry helpers.
7. **Lazy verification** in `brkga.py`, `ruleSweep.py` and
   `loaderOptimizer.py`, including the stability-independent non-elite order
   in `_breed` and `_migrate` (D16). Lazy = eager test.
8. **Benchmark** and record the numbers (section 13).
9. **Tester rework** (`TEST_PARAMETER_REDUCTION.md`).

Status: steps 1–7 done. Step 8 partly done (section 13.1: per-pallet times
measured, generations per minute on the full file not measured, 4 of 7
`huge_set.json` pallets not measured). Step 9 not started. The tests named in
steps 2, 4 and 7 are not written as a test file (section 15).

Files changed: `settings.py`, `emsLoader.py`, `layoutAnalyzer.py`,
`optimizer/emsDecoder.py` (step 1); new `staticEquilibrium.py` (steps 2–5);
`optimizer/evaluator.py`, `optimizer/optimizerSettings.py`,
`optimizer/geometry.py` (step 6); `optimizer/brkga.py`,
`optimizer/ruleSweep.py`, `optimizer/loaderOptimizer.py` (step 7). The
friction change of 10.7 touched `gzSimulator.py` and `loaderTester.py`.

---

## 17. Differences from the original plan

| Topic | Original plan | As built | Why | Section |
|---|---|---|---|---|
| Friction | 0.45 / 0.45 | 0.55 box/box, 0.65 box/deck | owner's decision | 11, 10.7 |
| Unstable at rest | LP infeasible → `a_max = 0` | explicit rest check first; then all four `a_max = 0` | the max-acceleration LP can be feasible for α > 0 even when α = 0 is not (overhang fixture gave 4.41 for braking) | 5.3 |
| `α_guard` | 2·g | 2·g·max(1, μ_deck) | stays above the physical bound for any μ | 5.3 |
| `a_max` field | dict | 4-tuple in `LOAD_CASES` order | hashable, comparable record | 7 |
| `worst_slack` | over all checked states | over failing states; 0 when stable | "passes" ⇔ 0, which the spec gate tests | 7 |
| Check 2 | cold per direction (v1) | one warm model per pallet, coefficients switched per case | cheaper, same result | 8.3 |
| Cache | early-exit failure upgraded by a full entry | exact mode in the key | results must not depend on cache history or worker count | 12 |
| Non-elite ties | broken by gene list | stable sorts over the merge order | mode-independent and keeps "older stays ahead" | 9.3 |
| Eager under gate `off` | — | verifies nothing during the search either | gate `off` has no search-time verification | 9.3 |
| `MIN_BOX_MASS_KG` | LP only | also the CoG metric | one mass definition | 11 |
