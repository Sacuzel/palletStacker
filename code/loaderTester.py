"""Loader comparison harness for the pallet stacker.

Runs two loaders on the same box-data JSON file and judges them the way the
optimizer judges its own candidates: with the optimizer's evaluator
(optimizer/evaluator.py), its stability gate and its objective. The tester
has no physics or weights of its own.

Comparison table (8 rows)
    HARD CHECKS        All boxes placed, Geometry violations (layoutAnalyzer)
    STABILITY GUARD    Units below spec, Worst margin. Stability is a guard,
                       not a goal: only failing the optimizer's gate counts.
                       With gate 'auto' and a base loader that misses the
                       spec, the gate is "no worse than the base loader".
    OBJECTIVE          Pallets used, Density score, CoG height
    INFO               Runtime (never decides)

Verdict: a loader that crashed loses. Otherwise the rows are compared top to
bottom on the evaluator's ranking key, which quantizes density and CoG to
DENSITY_RESOLUTION and COG_RESOLUTION_MM. The first row that differs decides;
smaller differences are ties.

* Which loaders are compared is set here (BASE_LOADER, COMPARISON_LOADER);
  ``settings.ACTIVE_LOADER`` is ignored.
* A loader name ``foo`` refers to the module ``pallet_stacker/fooLoader.py``,
  which must provide ``load_boxes(boxes) -> list[Pallet]``.
* Each loader receives its own freshly parsed boxes, so the runs cannot
  influence each other.
* Spec accelerations, stability unit, gate, density weights and resolutions
  live in optimizer/optimizerSettings.py. Changing them there changes the
  optimizer and this tester together.
* The only files written are the two Plotly layouts
  ``<results>/test_results/<loaderName>_layout.html``. Plotly JS is embedded
  in each HTML file so no extra asset files are created. No Gazebo output.

Run from the same directory as main.py:
    python loaderTester.py
"""

from __future__ import annotations

import importlib
import importlib.util
import sys
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field, replace
from math import ceil, isfinite
from pathlib import Path

from pallet_stacker import settings
from pallet_stacker.box import Box
from pallet_stacker.layoutAnalyzer import Finding, analyze_layout
from pallet_stacker.optimizer import optimizerSettings as opt
from pallet_stacker.optimizer.emsDecoder import BoxSpec, Layout, PalletSpec
from pallet_stacker.optimizer.evaluator import (
    EvalParams,
    Metrics,
    StabilityGate,
    evaluate,
    layout_from_pallets,
    ranking_key,
    resolve_gate,
)
from pallet_stacker.optimizer.loaderOptimizer import default_eval_params
from pallet_stacker.pallet import Pallet
from pallet_stacker.processBoxData import BoxDataError, parse_box_json, select_json_file


# ============================================================================
# TESTER SETTINGS (input / output only)
# ============================================================================

BASE_LOADER: str = "ems"            # reference algorithm
COMPARISON_LOADER: str = "optimizer"  # candidate algorithm
# Loaders that do not follow the pallet_stacker/<name>Loader.py convention.
# The module must provide load_boxes(boxes) -> list[Pallet].
LOADER_MODULES: dict[str, str] = {
    "optimizer": "pallet_stacker.optimizer",
}

# None opens the file dialog. A Path skips the dialog.
INPUT_FILE_PATH: Path | None = None

RESULTS_DIRECTORY: Path = settings.OUTPUT_DIRECTORY / "test_results"
WRITE_PLOTLY_LAYOUTS: bool = True
OPEN_PLOTLY_IN_BROWSER: bool = settings.PLOTLY_OPEN_IN_BROWSER


# ============================================================================
# REPORT TYPES
# ============================================================================

# layoutAnalyzer check that "All boxes placed" already counts.
_NOT_PACKED = "not_packed"

_RULE = "=" * 90


@dataclass(frozen=True, slots=True)
class PalletReport:
    """One row of the per-pallet table."""

    pallet_id: str
    box_count: int
    mass_kg: float
    height_mm: float
    fill: float                 # box volume / usable pallet volume
    envelope: float             # box volume / (footprint x load height)
    cog_mm: float
    margin: float               # worst a_crit / a_spec on this pallet
    below_spec: int             # units below the required margin


@dataclass(slots=True)
class RunReport:
    name: str
    ok: bool
    error: str = ""
    runtime_s: float = 0.0
    input_count: int = 0
    pallets: list[Pallet] = field(default_factory=list)
    packed: int = 0                                  # input boxes found on a pallet
    geometry_findings: tuple[Finding, ...] = ()      # layoutAnalyzer, minus not_packed
    metrics: Metrics | None = None                   # optimizer's evaluator
    key: tuple = ()                                  # ranking_key() under the gate
    pallet_reports: list[PalletReport] = field(default_factory=list)
    layout_path: Path | None = None

    @property
    def missing(self) -> int:
        return self.input_count - self.packed


@dataclass(frozen=True, slots=True)
class _Metric:
    """One row of the comparison table.

    value  raw value shown in the table (None = not available)
    tier   the part of the ranking key this row is judged on; None = info only
    """

    key: str
    label: str
    section: str
    value: Callable[[RunReport], float | None]
    fmt: Callable[[float], str]
    diff: Callable[[float], str]
    tier: Callable[[RunReport], tuple] | None


# ============================================================================
# MAIN
# ============================================================================

def main() -> int:
    _validate_tester_settings()
    params = default_eval_params()

    path = INPUT_FILE_PATH
    if path is None:
        path = select_json_file(settings.INPUT_DIRECTORY)
        if path is None:
            print("File selection cancelled.")
            return 0

    reference = parse_box_json(path)
    _print_intro(reference.source_path, reference.boxes, params)

    runs = [_run_loader(name, reference.source_path, params)
            for name in (BASE_LOADER, COMPARISON_LOADER)]

    # The gate is resolved from the base loader's result, exactly as the
    # optimizer resolves it from its baseline (plain emsLoader).
    # Without a gate (base crashed) no keys are needed: the crash decides.
    gate = _resolve_gate(runs[0], params)
    if gate is not None:
        for run in runs:
            if run.ok:
                run.key = ranking_key(run.metrics, gate, params)

    if WRITE_PLOTLY_LAYOUTS:
        _write_layouts(runs, reference.source_path)

    metrics = _metric_specs(reference.box_count, gate, params)
    _print_comparison(runs, metrics)
    _print_verdict(runs, metrics, gate, params)
    for run in runs:
        _print_pallet_table(run, params)
    return 0


def _module_name(loader: str) -> str:
    return LOADER_MODULES.get(loader, f"pallet_stacker.{loader}Loader")


def _run_loader(name: str, source: Path, params: EvalParams) -> RunReport:
    """Import, run and evaluate one loader on freshly parsed boxes."""
    print(f"Running {name!r} ...", end=" ", flush=True)
    try:
        module = importlib.import_module(_module_name(name))
        load_boxes = getattr(module, "load_boxes")
    except (ImportError, AttributeError) as exc:
        print("FAILED (import)")
        return RunReport(name=name, ok=False, error=f"import failed: {exc}")

    boxes = parse_box_json(source).boxes
    start = time.perf_counter()
    try:
        pallets = list(load_boxes(boxes))
    except Exception as exc:  # report any loader failure instead of aborting
        runtime = time.perf_counter() - start
        print(f"FAILED after {runtime:.2f} s")
        return RunReport(name=name, ok=False, error=f"{type(exc).__name__}: {exc}",
                         runtime_s=runtime, input_count=len(boxes))
    runtime = time.perf_counter() - start
    print(f"done in {runtime:.2f} s")

    run = RunReport(name=name, ok=True, runtime_s=runtime, input_count=len(boxes),
                    pallets=pallets)
    _evaluate_run(run, boxes, params)
    return run


def _resolve_gate(base: RunReport, params: EvalParams) -> StabilityGate | None:
    if not base.ok or base.metrics is None:
        return None
    return resolve_gate(opt.STABILITY_GATE, base.metrics, params)


def _write_layouts(runs: Sequence[RunReport], source: Path) -> None:
    from pallet_stacker.plotlyVisualizer import write_layout_html

    for run in runs:
        if not run.ok:
            continue
        run.layout_path = write_layout_html(
            run.pallets,
            RESULTS_DIRECTORY / f"{run.name}_layout.html",
            title=f"{run.name} loader - {source.name}",
            open_in_browser=OPEN_PLOTLY_IN_BROWSER,
            include_plotlyjs=True,
        )


# ============================================================================
# EVALUATION (layoutAnalyzer + optimizer evaluator; no physics here)
# ============================================================================

def _evaluate_run(run: RunReport, boxes: Sequence[Box], params: EvalParams) -> None:
    pallets = run.pallets
    analysis = analyze_layout(pallets, input_boxes=boxes, raise_on_error=False)
    run.packed = run.input_count - sum(
        1 for finding in analysis.findings if finding.check == _NOT_PACKED
    )
    run.geometry_findings = tuple(
        finding for finding in analysis.findings if finding.check != _NOT_PACKED
    )

    layout, box_specs, pallet_spec = layout_from_pallets(pallets, boxes)
    run.metrics = evaluate(layout, box_specs, pallet_spec, params)

    per_pallet = _pallet_metrics(layout, box_specs, pallet_spec, params)
    run.pallet_reports = [
        PalletReport(
            pallet_id=pallet.pallet_id,
            box_count=pm.box_count,
            mass_kg=pm.load_kg,
            height_mm=pm.stack_height_mm,
            fill=m.fill_rates[0],
            envelope=m.envelope_utilization,
            cog_mm=m.cog_height_mm,
            margin=m.stability_margin,
            below_spec=m.unstable_units,
        )
        for pallet, pm, m in zip(pallets, analysis.pallets, per_pallet, strict=True)
    ]


def _pallet_metrics(
    layout: Layout,
    box_specs: Sequence[BoxSpec],
    pallet_spec: PalletSpec,
    params: EvalParams,
) -> list[Metrics]:
    """evaluate() of every pallet on its own (per-pallet table only).

    Only density, CoG and stability are read; a one-pallet layout never
    holds all boxes, so its geometry flag is meaningless and ignored.
    """
    groups: list[list] = [[] for _ in range(layout.pallet_count)]
    for placement in layout.placements:
        groups[placement.pallet_index].append(replace(placement, pallet_index=0))
    return [
        evaluate(Layout(placements=tuple(group), pallet_count=1),
                 box_specs, pallet_spec, params)
        for group in groups
    ]


# ============================================================================
# METRIC DEFINITIONS
# ============================================================================

def _signed_int(v: float) -> str:
    n = int(round(v))
    return "0" if n == 0 else f"{n:+d}"


def _f_margin(v: float) -> str:
    return f"{v:.2f}" if isfinite(v) else "-"


def _d_margin(d: float) -> str:
    return f"{d:+.2f}" if isfinite(d) else "-"


def _metric_value(attr: str) -> Callable[[RunReport], float | None]:
    def value(run: RunReport) -> float | None:
        return None if run.metrics is None else getattr(run.metrics, attr)
    return value


def _unit_label(params: EvalParams) -> str:
    return "Load trees" if params.stability_unit == "load_tree" else "Boxes"


def _stability_section(gate: StabilityGate | None) -> str:
    if gate is None:
        return "STABILITY GUARD"
    if gate.mode == "off":
        return "STABILITY (gate off: reported only, never decides)"
    if gate.mode == "spec":
        return f"STABILITY GUARD - spec: margin >= {gate.min_margin:g}, no unit below spec"
    return (f"STABILITY GUARD - no worse than {BASE_LOADER!r}: margin >= "
            f"{gate.min_margin:.2f}, at most {gate.max_unstable_units} units below spec")


def _metric_specs(input_count: int, gate: StabilityGate | None,
                  params: EvalParams) -> list[_Metric]:
    """The 8 rows; ``tier`` slices the ranking key.

    ranking_key(): (gate flag, units over the gate, margin shortfall bucket,
                    pallets, -density bucket, CoG bucket, ...)
    Every tier is "lower is better"; the resolutions are already applied.
    The gate flag is 0 only when both violations are 0, so comparing
    (units) and then (flag, shortfall) orders exactly like the key itself.
    """
    hard, stability, objective, info = (
        "HARD CHECKS", _stability_section(gate), "OBJECTIVE", "INFO"
    )
    return [
        _Metric("placed", "All boxes placed", hard,
                lambda r: float(r.packed), lambda v: f"{int(v)}/{input_count}",
                _signed_int, lambda r: (r.missing,)),
        _Metric("geometry", "Geometry violations", hard,
                lambda r: float(len(r.geometry_findings)), lambda v: f"{int(v)}",
                _signed_int, lambda r: (len(r.geometry_findings),)),
        _Metric("units", f"{_unit_label(params)} below spec", stability,
                _metric_value("unstable_units"), lambda v: f"{int(v)}",
                _signed_int, lambda r: r.key[1:2]),
        _Metric("margin", "Worst margin", stability,
                _metric_value("stability_margin"), _f_margin,
                _d_margin, lambda r: (r.key[0], r.key[2])),
        _Metric("pallets", "Pallets used", objective,
                _metric_value("pallet_count"), lambda v: f"{int(v)}",
                _signed_int, lambda r: r.key[3:4]),
        _Metric("density", "Density score", objective,
                _metric_value("density_score"), lambda v: f"{v:.3f}",
                lambda d: f"{d:+.3f}", lambda r: r.key[4:5]),
        _Metric("cog", "CoG height", objective,
                _metric_value("cog_height_mm"), lambda v: f"{v:.0f} mm",
                lambda d: f"{d:+.0f} mm", lambda r: r.key[5:6]),
        _Metric("runtime", "Runtime", info,
                lambda r: r.runtime_s, lambda v: f"{v:.2f} s",
                lambda d: f"{d:+.2f} s", None),
    ]


def _winner(metric: _Metric, base: RunReport, comp: RunReport) -> int | None:
    """0 = base better, 1 = comparison better, None = tie / info / crashed."""
    if metric.tier is None or not (base.ok and comp.ok):
        return None
    a, b = metric.tier(base), metric.tier(comp)
    if a == b:
        return None
    return 0 if a < b else 1


def _deciding_row(runs: Sequence[RunReport],
                  metrics: Sequence[_Metric]) -> tuple[_Metric, int] | None:
    """First row (top to bottom) whose tier differs, and its winner."""
    base, comp = runs
    for metric in metrics:
        win = _winner(metric, base, comp)
        if win is not None:
            return metric, win
    return None


# ============================================================================
# CONSOLE OUTPUT
# ============================================================================

def _gate_rule_text(params: EvalParams) -> str:
    mode = opt.STABILITY_GATE
    if mode == "auto":
        return ("gate 'auto': meet the spec if the base loader does, "
                "otherwise be no worse than it")
    if mode == "spec":
        return f"gate 'spec': every unit must reach margin {params.required_margin:g}"
    if mode == "baseline":
        return "gate 'baseline': be no worse than the base loader"
    return "gate 'off': stability is reported only"


def _print_intro(source: Path, boxes: Sequence[Box], params: EvalParams) -> None:
    usable = settings.PALLET_LENGTH_MM * settings.PALLET_WIDTH_MM * settings.PALLET_MAX_HEIGHT_MM
    total_vol = sum(b.volume_mm3 for b in boxes)
    total_mass = sum(b.weight_kg for b in boxes)
    bound = ceil(total_vol / usable) if usable > 0 else 0
    basis = "volume"
    if settings.PALLET_MAX_LOAD_KG:
        bound = max(bound, ceil(total_mass / settings.PALLET_MAX_LOAD_KG))
        basis = "volume / weight"
    max_load = (f", max load {settings.PALLET_MAX_LOAD_KG:g} kg"
                if settings.PALLET_MAX_LOAD_KG else "")
    unit = "load tree (box + all it carries)" if params.stability_unit == "load_tree" else "box"

    lines = [
        _RULE,
        "PALLET LOADER COMPARISON",
        _RULE,
        f"Input        : {source.name}",
        f"Boxes        : {len(boxes)}   volume {total_vol * 1e-9:.3f} m3   "
        f"mass {total_mass:.1f} kg",
        f"Pallet       : {settings.PALLET_LENGTH_MM:g} x {settings.PALLET_WIDTH_MM:g} mm, "
        f"max height {settings.PALLET_MAX_HEIGHT_MM:g} mm{max_load}",
        f"Lower bound  : {bound} pallet(s) ({basis} only, ignores geometry)",
        f"Loaders      : base = {BASE_LOADER!r}, comparison = {COMPARISON_LOADER!r}",
        f"Stability    : tipping of each {unit}, after every placement",
        f"               spec travel {params.accel_travel_m_s2:g} m/s2 (both directions), "
        f"lateral {params.accel_lateral_m_s2:g} m/s2",
        f"               {_gate_rule_text(params)}",
        f"Resolution   : density {params.density_resolution:g}, "
        f"CoG {params.cog_resolution_mm:g} mm",
        "How to read  : rows are compared top to bottom; the first row that differs decides.",
        "               Hard checks must be complete / 0. Stability is a guard: only failing",
        "               the gate counts. Margin 1.00 = withstands exactly the spec acceleration.",
        _RULE,
        "",
    ]
    print("\n".join(lines))


def _render_table(
    columns: Sequence[tuple[str, int, str]],
    rows: Sequence[Sequence[str] | str],
) -> str:
    """columns: (header, width, '<' or '>'); a str row is a full-width section."""
    border = "+" + "+".join("-" * (w + 2) for _, w, _ in columns) + "+"
    inner = len(border) - 4

    def line(cells: Sequence[str]) -> str:
        out = []
        for text, (_, width, align) in zip(cells, columns):
            text = text if len(text) <= width else text[: width - 1] + "~"
            out.append(f"{text:{align}{width}}")
        return "| " + " | ".join(out) + " |"

    out = [border, line([h for h, _, _ in columns]), border.replace("-", "=")]
    for row in rows:
        if isinstance(row, str):
            if out[-1] not in (border, border.replace("-", "=")):
                out.append(border)
            text = row if len(row) <= inner else row[: inner - 1] + "~"
            out.append(f"| {text:<{inner}} |")
            out.append(border)
        else:
            out.append(line(row))
    out.append(border)
    return "\n".join(out)


def _cell(metric: _Metric, run: RunReport) -> str:
    if not run.ok:
        return "FAILED"
    value = metric.value(run)
    return "-" if value is None else metric.fmt(value)


def _print_comparison(runs: Sequence[RunReport], metrics: Sequence[_Metric]) -> None:
    base, comp = runs
    for run in runs:
        if not run.ok:
            print(f"\n!! Loader {run.name!r} failed: {run.error}")

    decided = _deciding_row(runs, metrics)
    width = max(11, len(base.name), len(comp.name))
    columns = (
        ("Metric", 24, "<"),
        (base.name, width, ">"),
        (comp.name, width, ">"),
        ("Difference", 10, ">"),
        ("Better", width + 5, "<"),
    )

    rows: list[Sequence[str] | str] = []
    section = ""
    for metric in metrics:
        if metric.section != section:
            section = metric.section
            rows.append(section)
        a = metric.value(base) if base.ok else None
        b = metric.value(comp) if comp.ok else None
        diff = "-" if a is None or b is None else metric.diff(b - a)
        if metric.tier is None:
            better = ""
        elif not (base.ok and comp.ok):
            better = "-"
        else:
            win = _winner(metric, base, comp)
            better = "tie" if win is None else runs[win].name
            if decided is not None and decided[0] is metric:
                better += "  <--"
        rows.append((metric.label, _cell(metric, base), _cell(metric, comp), diff, better))

    print()
    print(f"COMPARISON  (difference = {comp.name} - {base.name})")
    print(_render_table(columns, rows))
    for run in runs:
        if run.layout_path is not None:
            print(f"Plotly layout ({run.name}): {run.layout_path}")


def _print_verdict(runs: Sequence[RunReport], metrics: Sequence[_Metric],
                   gate: StabilityGate | None, params: EvalParams) -> None:
    base, comp = runs
    print()
    if not base.ok and not comp.ok:
        print("VERDICT: Both loaders failed; no comparison possible.")
        return
    if not base.ok or not comp.ok:
        good, bad = (comp, base) if not base.ok else (base, comp)
        print(f"VERDICT: {good.name!r} is better: {bad.name!r} did not complete ({bad.error}).")
        note = _requirement_note([good], gate, params)
        if note:
            print(note)
        return

    decided = _deciding_row(runs, metrics)
    if decided is None:
        print("VERDICT: Tie within resolution on every row.")
    else:
        metric, win = decided
        print(f"VERDICT: {runs[win].name!r} is better. "
              f"Decided by: {metric.label} ({_decision_detail(metric, runs, gate)}).")
    note = _requirement_note(runs, gate, params)
    if note:
        print(note)


def _decision_detail(metric: _Metric, runs: Sequence[RunReport],
                     gate: StabilityGate | None) -> str:
    text = ", ".join(f"{run.name} {_cell(metric, run)}" for run in runs)
    if gate is not None and metric.key == "units":
        text += f"; gate allows {gate.max_unstable_units}"
    elif gate is not None and metric.key == "margin":
        text += f"; gate requires {gate.min_margin:.2f}"
    return text


def _requirement_note(runs: Sequence[RunReport], gate: StabilityGate | None,
                      params: EvalParams) -> str:
    """One NOTE line naming the checks each completed loader fails."""
    failing = [(run, _failures(run, gate, params)) for run in runs if run.ok]
    failing = [(run, reasons) for run, reasons in failing if reasons]
    if not failing:
        return ""
    if len(failing) == 1:
        run, reasons = failing[0]
        return f"NOTE: {run.name!r} fails: {'; '.join(reasons)}."
    parts = " | ".join(f"{run.name!r}: {'; '.join(reasons)}" for run, reasons in failing)
    return f"NOTE: both loaders fail a check. {parts}."


def _failures(run: RunReport, gate: StabilityGate | None, params: EvalParams) -> list[str]:
    reasons: list[str] = []
    if run.missing:
        reasons.append(f"{run.missing} of {run.input_count} boxes not placed")
    if run.geometry_findings:
        reasons.append(f"{len(run.geometry_findings)} geometry violation(s), "
                       f"first: {run.geometry_findings[0].message}")
    m = run.metrics
    if m is None:
        return reasons
    if not m.geometry_ok and not run.geometry_findings:
        reasons.append("the optimizer's geometry check failed (bounds or support)")
    if gate is not None and m.geometry_ok and not gate.passes(m):
        unit = _unit_label(params).lower()
        reasons.append(f"stability gate '{gate.mode}': {m.unstable_units} {unit} below "
                       f"spec (allowed {gate.max_unstable_units}), worst margin "
                       f"{_f_margin(m.stability_margin)} (required {gate.min_margin:.2f})")
    return reasons


def _print_pallet_table(run: RunReport, params: EvalParams) -> None:
    if not run.ok or not run.pallet_reports:
        return
    columns = (
        ("Pallet", 11, "<"),
        ("Boxes", 5, ">"),
        ("Mass kg", 8, ">"),
        ("Height mm", 9, ">"),
        ("Fill", 7, ">"),
        ("Envelope", 8, ">"),
        ("CoG mm", 6, ">"),
        ("Margin", 6, ">"),
        ("Below spec", 10, ">"),
    )
    rows: list[Sequence[str] | str] = [
        (
            r.pallet_id,
            str(r.box_count),
            f"{r.mass_kg:.1f}",
            f"{r.height_mm:.0f}",
            f"{100 * r.fill:.1f} %",
            f"{100 * r.envelope:.1f} %",
            f"{r.cog_mm:.0f}",
            _f_margin(r.margin),
            str(r.below_spec),
        )
        for r in run.pallet_reports
    ]
    unit = _unit_label(params).lower()
    print()
    print(f"PER PALLET - {run.name}   (Fill = of usable volume, Envelope = of loaded "
          f"height; Below spec = {unit})")
    print(_render_table(columns, rows))


# ============================================================================
# VALIDATION
# ============================================================================

def _validate_tester_settings() -> None:
    if BASE_LOADER.strip() == COMPARISON_LOADER.strip():
        raise ValueError("BASE_LOADER and COMPARISON_LOADER must be different loaders.")
    for loader in (BASE_LOADER, COMPARISON_LOADER):
        module = _module_name(loader)
        try:
            found = importlib.util.find_spec(module) is not None
        except (ImportError, ValueError):
            found = False
        if not found:
            raise ValueError(f"Loader {loader!r}: module {module!r} not found.")


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (BoxDataError, ValueError, RuntimeError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        raise SystemExit(1) from exc
