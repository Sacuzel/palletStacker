# Test parameter reduction (`loaderTester.py`)

Design specification for cutting `loaderTester.py` down to a handful of
metrics a person can read at a glance. It also makes the tester judge loaders
by the same objective and the same physics as the optimizer.

Depends on `STATIC_EQUILIBRIUM_STABILITY.md` (the LP stability module).
Implement that one first.

> **Status (2026-12-13): implemented, not yet tested.** Section 13 lists the
> changed files and where the code deviates from this plan.

---

## 1. Why the current tester is hard to read

`loaderTester.py` prints **28 metric rows**, 19 of them weighted with
hand-picked weights in `_metric_specs()`, and has about **16 settings** of its
own. Four structural problems:

1. **The same fact is counted many times.** Pallet count, volume utilization
   and fill density all describe density. The worst critical acceleration,
   the X and Y accelerations, the per-pallet mean and three "at risk" counts
   all describe one stability limit. In the weighted vote (`_print_verdict`),
   a loader that is slightly more stable collects 15+ points from that single
   fact.
2. **It has its own physics.** `_analyse_pallet` uses a load-path CoG,
   sliding and a "restrained face" heuristic. The optimizer's evaluator uses
   tilted gravity, and the LP will be a third model. Different models can
   give different verdicts on the same pallet.
3. **It tests a different spec.** `REFERENCE_ACCELERATIONS_G` uses
   EN 12195-1 road values (0.30 / 0.50 / 0.80 g). The requirements document
   specifies 2.0 / 3.0 / 2.0 m/s² (about 0.20 / 0.31 / 0.20 g). Friction is
   0.45 in the tester versus 0.55 / 0.65 in the Gazebo settings.
4. **Several rows describe how a layout was built, not how it performs.**
   Support ratio, roughness, trapped voids and side restraint are useful
   heuristics *inside* a loader. They aren't outcomes to judge a pallet by.

## 2. Principle

> The tester judges loaders by **the optimizer's own objective**, computed by
> **the optimizer's own evaluator**, using **the one stability module**.

Consequences:

- One definition of "better" in the whole project. If the tester and the
  optimizer disagree, one of them has a bug.
- No weights. The verdict is lexicographic: the first tier that differs
  decides.
- No physics settings in the tester. Physical values live in `settings.py`
  (STABILITY PHYSICS section), and objective resolutions live in
  `optimizerSettings.py`.

---

## 3. Fate of every current row

Rows as defined in `loaderTester.py` → `_metric_specs()`:

| # | Current row (key) | Fate | Reason |
|---|---|---|---|
| 1 | Boxes placed (`boxes_placed`) | **Kept**, as the hard check "All boxes placed" | Core requirement: every box must be packed |
| 2 | Pallets used (`pallets`) | **Kept** | Objective tier 1 |
| 3 | Residual pallets excluded (`excluded`) | Removed | Residual exclusion is removed (section 7) |
| 4 | Volume utilization (`vol_util`) | Removed, covered by the density score | For a fixed order it is box volume / pallet count, so redundant with pallet count + density |
| 5 | Fill density of loaded envelope (`fill_density`) | **Merged** into the density score | This is the density score's envelope part |
| 6 | Voids trapped under top surface (`trapped_void`) | Removed | Construction heuristic; its effect shows up in density and stability |
| 7 | Top-surface roughness (`roughness`) | Removed | Construction heuristic |
| 8 | Mean load height (`mean_height`) | Moved to the per-pallet table (Height) | Diagnostic |
| 9 | Load mass density (`mass_density`) | Removed | Depends on the input, not the loader |
| 10 | Mean support ratio (`support_mean`) | Removed | The LP judges support mechanically |
| 11 | Minimum support ratio (`support_min`) | Removed | same |
| 12 | Boxes with < 80% support (`low_support`) | Removed | same |
| 13 | Floating boxes (`floating`) | **Merged** into "Geometry violations" | `layoutAnalyzer.py` already detects them |
| 14 | Load-path CoG outside support (`static_fail`) | **Replaced** by "Boxes failing stability" | LP hard check |
| 15 | Smallest CoG margin to support edge (`static_margin`) | **Replaced** by "Stability margin" | LP check 2 |
| 16 | CoG height / load height (`cog_ratio`) | Removed | CoG height (row 17) stays |
| 17 | CoG height above deck (`cog_height`) | **Kept** | Objective tie-breaker; the evaluator's definition (mass-weighted over all pallets) |
| 18 | Largest horizontal CoG offset (`cog_offset`) | Removed | Covered by the LP |
| 19 | Critical accel., worst direction (`acc_worst`) | **Replaced** by "Stability margin" | LP `a_max` / spec |
| 20 | Critical accel., forklift axis (`acc_x`) | Moved to the per-pallet table (`a_max` travel) | Diagnostic |
| 21 | Critical accel., lateral (`acc_y`) | Moved to the per-pallet table (`a_max` lateral) | Diagnostic |
| 22 | Critical accel., mean of pallets (`acc_mean`) | Removed | The weakest pallet is what matters |
| 23–25 | At risk @0.30 / 0.50 / 0.80 g (`risk_0..2`) | Removed | Wrong spec; replaced by the hard check + margin |
| 26 | Boxes not side-restrained (`exposed`) | Removed | The LP models side contacts directly |
| 27 | Loader runtime (`runtime`) | **Kept**, info only | Never decides the verdict |
| 28 | Runtime per box (`ms_per_box`) | Removed | Derivable from runtime |

## 4. The new table: 8 rows

| Tier | Row | Definition | Unit / format | Compared at |
|---|---|---|---|---|
| Hard | **All boxes placed** | placed / input boxes | `120/120` | exact; must be complete |
| Hard | **Geometry violations** | `Finding`s of `layoutAnalyzer.analyze_layout()` (overlap, floating, out of bounds, height, orientation, boxes placed twice), excluding the never-packed-box finding, which row 1 already counts | count | exact; must be 0 |
| Hard | **Boxes failing stability** | distinct boxes needing slack in any intermediate state (LP hard check, full replay) | count | exact; must be 0 |
| 1 | **Pallets used** | pallet count; the lower bound is shown in the header | count | exact |
| 2 | **Density score** | `Metrics.density_score` = `DENSITY_WEIGHT_SSF` × mean squared fill + `DENSITY_WEIGHT_ENVELOPE` × envelope utilization | 3 decimals | `DENSITY_RESOLUTION` (0.001) |
| 3 | **Stability margin** | weakest pallet: min over directions of `a_max(d) / a_spec(d)` (1.00 = exactly the spec) | 2 decimals | `STABILITY_MARGIN_RESOLUTION` (0.05) |
| 4 | **CoG height** | `Metrics.cog_height_mm` | mm | `COG_RESOLUTION_MM` (10 mm) |
| Info | **Runtime** | loader wall-clock time | s | not compared |

The columns stay as today (`Metric | base | comparison | Difference |
Better`). "Better" uses the row's resolution: a difference within resolution
shows `tie`. The row that decided the verdict is marked `<--`.

## 5. The verdict

### 5.1 Rule

1. If a loader **crashed**, the other one wins (unchanged behaviour).
2. Otherwise, build each loader's ranking key with the evaluator's own
   `ranking_key()` (`optimizer/evaluator.py`), using a fixed `"spec"` gate.
   Compare the keys tier by tier, quantized:

   hard-check failures → pallets → density → stability margin → CoG

3. The first tier that differs decides. If all quantized tiers are equal, the
   verdict is **"tie within resolution"**. Sub-resolution noise never decides.

### 5.2 Output

One sentence naming the deciding tier and the two values, plus at most one
note line:

```
VERDICT: 'optimizer' is better. Decided by: Density score (0.742 vs 0.718).
```

```
VERDICT: 'optimizer' is better. Decided by: Boxes failing stability (ems 2, optimizer 0).
NOTE: 'ems' fails the stability requirement: 2 boxes, first at PALLET-002 placement 17 (+T).
```

```
VERDICT: Tie within resolution on every tier.
```

When both fail a hard check, the verdict still ranks them (fewer failures
wins) and the note says that neither meets the requirement.

### 5.3 What disappears

The weighted points, the per-section point sums, the "too close to call"
logic, the reasons list and the trade-offs list (`_print_verdict`, the
`_Metric.weight` field and `_winner`'s relative tolerance).

## 6. Per-pallet table

One table per loader (`_print_pallet_table`). This is where the diagnostic
detail lives:

| Column | Meaning |
|---|---|
| Pallet | pallet id |
| Boxes | box count |
| Mass kg | load mass |
| Height mm | load height |
| Fill | box volume / usable pallet volume |
| Envelope | box volume / (footprint × load height) |
| CoG mm | pallet CoG height |
| a_max T | min of `a_max(+T)`, `a_max(-T)` in m/s² |
| a_max L | min of `a_max(+L)`, `a_max(-L)` in m/s² |
| Fails | `-`, or `n boxes, first @k (+T)` from the stability record |

## 7. Residual pallet exclusion is removed

`EXCLUDE_RESIDUAL_PALLET` and `_mark_residual` were added because a
near-empty last pallet skewed **averaged** metrics (mean support, mean
critical acceleration, risk percentages). Those rows are gone. The new rows
are totals (pallets, failures), minima (stability margin) or the optimizer's
objective, which is defined over **all** pallets. Excluding a pallet from the
density score would make the tester disagree with the optimizer. The
per-pallet table still shows the residual pallet's low fill for anyone who
wants to see it.

## 8. Settings

**Kept in `loaderTester.py`** (input/output only, 7 settings):
`BASE_LOADER`, `COMPARISON_LOADER`, `LOADER_MODULES`, `INPUT_FILE_PATH`,
`RESULTS_DIRECTORY`, `WRITE_PLOTLY_LAYOUTS`, `OPEN_PLOTLY_IN_BROWSER`.

**Removed** (13):

| Setting | Goes where |
|---|---|
| `GRAVITY_MPS2` | `settings.GRAVITY_M_S2` |
| `MU_BOX_ON_BOX` | `settings.MU_BOX_ON_BOX` |
| `MU_BOX_ON_PALLET` | `settings.MU_BOX_ON_DECK` |
| `MIN_BOX_MASS_KG` | `settings.MIN_BOX_MASS_KG` |
| `CONTACT_TOL_MM` | `settings.SUPPORT_FLUSH_TOL_MM` |
| `RESTRAINT_MIN_FACE_FRACTION` | deleted (the LP models side contacts) |
| `REFERENCE_ACCELERATIONS_G` | deleted (the spec comes from `settings.ACCEL_*`) |
| `LOW_SUPPORT_THRESHOLD` | deleted |
| `TIE_RELATIVE_TOL` | deleted (objective resolutions are used) |
| `CLEAR_WIN_FRACTION` | deleted |
| `VERDICT_REASONS` | deleted |
| `VERDICT_TRADEOFFS` | deleted |
| `EXCLUDE_RESIDUAL_PALLET` | deleted (section 7) |

Changing the spec, the friction or a resolution in its one home updates the
optimizer and the tester together.

## 9. Printed introduction

`_print_intro` shrinks to the facts needed to read the table:

```
==========================================================================================
PALLET LOADER COMPARISON
==========================================================================================
Input        : groceryBoxesSerialGroups.json
Boxes        : 120   volume 2.315 m3   mass 812.4 kg
Pallet       : 1200 x 800 mm, max height 1800 mm
Lower bound  : 2 pallets (volume only, ignores geometry)
Loaders      : base = 'ems', comparison = 'optimizer'
Spec         : travel 3.0 m/s2 (both directions), lateral 2.0 m/s2, safety factor 1.0
               friction box/box 0.45, box/deck 0.45; checked after every placement
How to read  : hard checks must be complete / 0. Then rows are compared top to bottom;
               the first row that differs by more than its resolution decides.
               Stability margin 1.00 = withstands exactly the spec acceleration.
==========================================================================================
```

## 10. Example output

Illustrative numbers only:

```
COMPARISON  (difference = optimizer - ems)
+--------------------------+------------+------------+------------+----------------+
| Metric                   |        ems |  optimizer | Difference | Better         |
+==========================+============+============+============+================+
| HARD CHECKS                                                                      |
+--------------------------+------------+------------+------------+----------------+
| All boxes placed         |    120/120 |    120/120 |          - | tie            |
| Geometry violations      |          0 |          0 |          - | tie            |
| Boxes failing stability  |          0 |          0 |          - | tie            |
+--------------------------+------------+------------+------------+----------------+
| OBJECTIVE                                                                        |
+--------------------------+------------+------------+------------+----------------+
| Pallets used             |          3 |          3 |          0 | tie            |
| Density score            |      0.718 |      0.742 |     +0.024 | optimizer  <-- |
| Stability margin         |       1.09 |       1.21 |      +0.12 | optimizer      |
| CoG height               |     512 mm |     498 mm |     -14 mm | optimizer      |
+--------------------------+------------+------------+------------+----------------+
| INFO                                                                             |
+--------------------------+------------+------------+------------+----------------+
| Runtime                  |     0.41 s |   612.30 s |            |                |
+--------------------------+------------+------------+------------+----------------+

VERDICT: 'optimizer' is better. Decided by: Density score (0.742 vs 0.718).
```

## 11. Code changes (by file and section)

### `optimizer/evaluator.py`

- Add `layout_from_pallets(pallets, input_boxes) -> tuple[Layout,
  tuple[BoxSpec, ...], PalletSpec]` as an adapter for finished loader output.
  **Placement order = arrival order in the input JSON.** Map `box_id` → index
  in the parsed input list and sort each pallet's boxes by it. Do not rely on
  `Pallet.boxes` dict order, because the optimizer builds its pallets with
  `add_prevalidated_boxes`.
- `evaluate()` takes a verification argument so the tester can request full
  (non-early-exit) stability verification.

### `loaderTester.py`

| Section / function | Change |
|---|---|
| TESTER SETTINGS | keep the 7 I/O settings, delete the other 13 (section 8) |
| REPORT TYPES: `_Body`, `PalletReport`, `_Metric` | `_Body` deleted. `PalletReport` reduced to the per-pallet columns (section 6). `_Metric` loses `weight` and gets `resolution` |
| `_analyse_pallet`, `_bodies`, `_surface_metrics`, `_convex_hull`, `_signed_margin` | deleted; replaced by `layout_from_pallets` → `evaluate()` → `ranking_key()` |
| `_mark_residual` | deleted |
| `_aggregate` | replaced by reading `Metrics` and the layoutAnalyzer report |
| `_metric_specs` | the 8 rows of section 4 |
| `_winner` | uses each row's resolution instead of `TIE_RELATIVE_TOL` |
| `_print_intro` | section 9 |
| `_print_comparison` | unchanged layout; adds the `<--` marker |
| `_print_pallet_table` | section 6 columns |
| `_print_verdict` | section 5 |
| `_validate_tester_settings` | only checks the two loader names (different, resolvable) |
| `_write_layouts` | unchanged (Plotly files only, no Gazebo) |

## 12. Acceptance criteria

1. **Same answer as the optimizer**: for `optimizer` vs `ems` on the same
   input, the tester's verdict matches comparing the optimizer's final best
   ranking key with its baseline key.
2. **No duplicate physics**: `loaderTester.py` contains no contact, CoG or
   acceleration computation of its own (grep for `mu`, `friction` and
   `a_crit` returns only display text).
3. **Settings**: only the 7 I/O settings remain in the tester. Changing
   `settings.ACCEL_BRAKING_M_S2` changes both the optimizer's gate and the
   tester's hard check.
4. **Readability**: the comparison table plus verdict fit in about 30 lines;
   the per-pallet tables come after.
5. **Determinism**: running the tester twice on the same input prints
   identical tables (runtime excepted).

## 13. Implementation status

Implemented 2026-12-13. Not yet tested.

### 13.1 Changed files

| File | Change |
|---|---|
| `optimizer/evaluator.py` | New `layout_from_pallets()` and `eval_params_from_settings()`. New field `Metrics.pallet_cog_heights_mm`. `evaluate()` already had `stability=` from the LP work. It gains an optional `progress` callback (`StabilityProgress`), called before and after each pallet's LP check; the optimizer doesn't pass one |
| `optimizer/loaderOptimizer.py` | `_eval_params()` calls `eval_params_from_settings()`, so the optimizer and the tester build their `EvalParams` in one place |
| `loaderTester.py` | Rewritten as in section 11: 7 I/O settings, 8 rows, a lexicographic verdict and the section 6 per-pallet table. No physics, numpy, weights or residual logic is left |

### 13.2 Deviations from the plan

| # | Plan | As built | Why |
|---|---|---|---|
| 1 | `_Metric` gets `resolution`; `_winner` uses it (section 11) | `_Metric` gets `tier`, a slice of the `ranking_key()` tuple. `_winner` and the verdict both compare tiers | The resolutions are applied once, inside `ranking_key()`. The Better column and the verdict can't disagree, and the tester can't drift from the optimizer |
| 2 | "Boxes failing stability" compares a count | It compares the ranking key's (failing boxes, worst-slack bucket). If the counts are equal, the smaller worst slack wins, and the verdict sentence prints both slacks | Same order as the optimizer's hard tier |
| 3 | `layout_from_pallets` returns specs for the input boxes | Specs for **placed** boxes only. Unknown box ids come after the known ones, in pallet order | If boxes were missing, `evaluate()` would mark the layout `geometry_ok = False` and skip stability. Row 1 counts missing boxes anyway |
| 4 | Per-pallet CoG (section 6) | Read from the new `Metrics.pallet_cog_heights_mm` | The tester computes no CoG itself (acceptance 2). The mass floor matches the evaluator's |
| 5 | Verdict detail `(0.742 vs 0.718)` | `(ems 0.718, optimizer 0.742)` for every row | One format for all rows, and the names make the order obvious |
| 6 | Intro of section 9 | Adds a `Resolution` line. The lower bound includes weight when `PALLET_MAX_LOAD_KG` is set | The reader sees why a small difference is a tie. The bound stays correct |
| 7 | Output order | Intro, comparison table, VERDICT (+ NOTE), then the per-pallet tables | Acceptance 4: the verdict sits right below the table |
| 8 | Runtime row: no difference | Shows the difference; Better is blank | Informational only |
| 9 | `_validate_tester_settings` | Also fails when a loader module can't be found (`importlib.util.find_spec`) | "resolvable" in section 11 |
| 10 | NOTE text | One line listing every failed hard check per loader (missing boxes, first geometry finding, failing boxes with the first failure as pallet, placement, box id and load case) | Covers the "both fail" case of section 5.2 in the same line |

### 13.3 Limits

- **Acceptance 1 holds only when the optimizer's gate resolved to `spec`.**
  - With `auto`, a baseline that fails the spec makes the optimizer use the `baseline` gate. The optimizer then ranks pallets first, while the tester (fixed `spec` gate) ranks the failing-box count first. The two can then name different deciding tiers.
  - With gate `off`, the optimizer ignores stability completely.
  - In both cases, the tester answers "which layout is better against the requirement". The optimizer answers "which is better under the gate it ran with".
- When `evaluate()` finds a box outside the pallet limits, stability is not checked ("not checked" in the table and the NOTE). layoutAnalyzer also reports that box as a geometry violation, so a hard check above already decides.
- **Placement order is arrival order (section 11).** For loaders that do not place in arrival order, the intermediate states the LP checks may differ from the real build order. Both current loaders place in arrival order.

### 13.4 What to test

1. Run `python loaderTester.py` on a small input (e.g. `cut_1_sequence_0000_to_0009`).
   - The comparison table and verdict should take about 30 lines.
   - Exactly one row has `<--`, and it is the row named in the VERDICT.
2. Run it twice on the same input. Every table should be identical except for runtime.
3. Use an input where the optimizer's log says the gate resolved to `spec`.
   - The tester's verdict should match the optimizer's final best against its baseline (acceptance 1).
4. Change `settings.ACCEL_BRAKING_M_S2`. The Spec line, the a_max/margin values and the failing-box counts should all follow (acceptance 3).
5. Set `BASE_LOADER` to a name with no module. The tester should exit with `Loader '...': module '...' not found.`
6. Make a loader raise (e.g. temporarily). The other loader wins, and the comparison table shows `FAILED`.
7. Run an optimizer smoke run. `_eval_params` now comes from `eval_params_from_settings`, and the per-pallet CoG field changes the summation order of `cog_height_mm` (last-bit differences only).
