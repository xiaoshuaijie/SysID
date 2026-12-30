"""Offline session loading, matched benchmark comparisons and Helm exports."""
import json
import math
from pathlib import Path
from statistics import fmean

import numpy as np

from .fit_models import IdentModel
from .sim import validate_param
from .swd_mailbox import GimbalTuneParamV1, PARAM_FIELDS, TrajKind


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def load_param(source):
    """Accept a full wire parameter dictionary, best.json or session summary."""
    if isinstance(source, (str, Path)):
        source = read_json(source)
    if isinstance(source, GimbalTuneParamV1):
        param = source.copy()
    else:
        values = source.get("params", source)
        if set(values) != {"flags", *PARAM_FIELDS}:
            raise ValueError("Expected all GimbalTuneParamV1 fields and no extra keys")
        if type(values["flags"]) is not int or not 0 <= values["flags"] <= 7:
            raise ValueError("Invalid controller flags")
        param = GimbalTuneParamV1(**values)
    validate_param(param)
    return param


def _float(value):
    # Shortest decimal that recovers the exact float32 mailbox value.
    return np.format_float_positional(np.float32(value), trim="0") + "f"


def render_helm_yaml_snippet(param, model=None):
    """Render only the tunable keys inside the gimbal param mapping."""
    p = load_param(param)
    if model is not None:
        p = model.to_param(p)
        validate_param(p)
    lines = []
    for axis in ("yaw", "pit"):
        for loop, name in (("ang", "angle"), ("omg", "omega")):
            gains = [getattr(p, f"{axis}_{loop}_p")]
            gains.extend([0.] * 3 if loop == "ang" else
                         [getattr(p, f"{axis}_omg_{k}") for k in ("i", "d", "i_limit")])
            gains.append(getattr(p, f"{axis}_{loop}_out_limit"))
            circular = "true" if axis == "yaw" and loop == "ang" else "false"
            values = ", ".join(["1.0f", *map(_float, gains), circular])
            lines.append(f"pid_{axis}_{name}: '{{{values}}}'")
    for key in ("pit_lc", "pit_theta", "yaw_k", "j_pit", "j_yaw"):
        lines.append(f"{key}: {_float(getattr(p, key))}")
    lines.extend(["mbc:", f"  enable_pit: {str(bool(p.flags & p.ENABLE_MBC_PIT)).lower()}",
                  f"  enable_yaw: {str(bool(p.flags & p.ENABLE_MBC_YAW)).lower()}"])
    for key in PARAM_FIELDS:
        if key.startswith("mbc_"):
            lines.append(f"  {key[4:]}: {_float(getattr(p, key))}")
    lines.append(f"  coupling: {str(bool(p.flags & p.MBC_COUPLING)).lower()}")
    return "\n".join(lines) + "\n"


def load_group(path, label=None):
    path = Path(path)
    if path.is_dir():
        path /= "summary.json"
    group = read_json(path)
    group["label"] = label or group.get("label") or path.parent.name
    return group


def _row(cells):
    return "| " + " | ".join(str(v).replace("|", "\\|").replace("\n", " ") for v in cells) + " |"


def _header(*cells):
    return [_row(cells), _row(["---"] * len(cells))]


def _number(value):
    return f"{value:.6g}" if value is not None and math.isfinite(value) else "n/a"


def render_diagnostics(model):
    data = model.to_dict() if isinstance(model, IdentModel) else model
    keys = ("r2", "holdout_rmse", "cond", "n_samples", "delay_ms", "tau_act_ms",
            "integral_rel_error")
    lines = ["## Identification diagnostics", "", *_header("Fit", *keys, "Warnings")]
    for key in ("gravity", "pitch", "yaw"):
        part = data.get(key)
        if part:
            lines.append(_row([key, *(_number(part.get(k)) for k in keys),
                               ", ".join(part["warnings"]) or "none"]))
    return "\n".join(lines)


_METRICS = ("cost", "err_rms", "err_p95", "err_max", "ss_err", "rise_time_s",
            "settling_time_s", "overshoot_pct", "ringback_count", "sat_ratio", "u_rms",
            "chatter_rms", "cross_rms")


def _issues(result):
    return {k for k, v in result.items()
            if v and (k.endswith("veto") or k in ("aborted", "guard_fault", "not_run"))}


def _safe(result):
    return not _issues(result) and result.get("cost") is not None and math.isfinite(result["cost"])


def _aggregate(group):
    results = group["results"]
    row = {}
    for metric in _METRICS:
        values = [r.get(metric) for r in results if r.get(metric) is not None]
        row[metric] = fmean(values) if values else None
    row["cost"] = group.get("cost", row["cost"])
    for result in results:
        row.update(dict.fromkeys(_issues(result), True))
        if not _safe(result):
            row["cost"] = None
    return row


def select_group(groups, selected_group=None):
    eligible = [g for g in groups if _safe(_aggregate(g))
                and (selected_group is None or g["label"] == selected_group)]
    if not eligible:
        raise ValueError("No eligible group for export (unknown, vetoed or missing cost)")
    return min(eligible, key=lambda g: _aggregate(g)["cost"])


def _comparison(labels, rows):
    lines = _header("Metric", *labels)
    for key in _METRICS:
        base = rows[0].get(key)
        cells = [key, _number(base)]
        for row in rows[1:]:
            value = row.get(key)
            cell = _number(value)
            if all(v is not None and math.isfinite(v) for v in (base, value)):
                delta = value - base
                pct = f"{delta / base:+.1%}" if base else "n/a"
                cell += f" ({delta:+.4g}, {pct})"
            cells.append(cell)
        lines.append(_row(cells))
    indicators = [", ".join(sorted(_issues(r))) or ("none" if _safe(r) else "invalid cost")
                  for r in rows]
    lines.append(_row(["Veto / abort", *indicators]))
    return lines


def _trial_summary(trials):
    vetoed = sum(bool(t.get("rejected")) or any(not _safe(m) for m in t.get("metrics", []))
                 for t in trials)
    errors = sum(bool(t.get("error") or t.get("rollback_error")) for t in trials)
    return ["## Trials and rollback", "",
            *_header("Total trials", "Promoted", "Rolled back", "Vetoed", "Errored"),
            _row([len(trials), sum(bool(t.get("promoted")) for t in trials),
                  sum(bool(t.get("rolled_back")) for t in trials), vetoed, errors])]


def render_ab_report(groups, *, model=None, trials=None, selected_group=None):
    """Compare ordered benchmark summaries. Diagnostics never alter measured gains."""
    if isinstance(groups, dict):
        groups = [dict(g, label=name) for name, g in groups.items()]
    labels = [g["label"] for g in groups]
    if len(labels) < 2 or len(set(labels)) != len(labels):
        raise ValueError("Use at least two groups with unique labels")
    configs = groups[0]["configs"]
    if not configs or any(g["configs"] != configs or len(g["results"]) != len(configs)
                          for g in groups):
        raise ValueError("Groups require identical benchmark trajectories and complete results")
    selected = select_group(groups, selected_group)
    sources = {True: "simulation", False: "hardware", None: "unspecified"}
    labels = [f"{g['label']} ({sources[g.get('sim')]})" for g in groups]
    lines = ["# Gimbal A/B comparison", "",
             f"Baseline **{labels[0]}**. Parentheses show absolute delta and percentage "
             "change from baseline. Lower cost is better.", "",
             "## Aggregate", "",
             "Arithmetic means across trajectories with available values. "
             "Unavailable or unreached measurements and percentages from zero are n/a.", "",
             *_comparison(labels, [_aggregate(g) for g in groups]), "", "## Per trajectory"]
    for i, config in enumerate(configs):
        kind = config["kind"]
        name = kind if isinstance(kind, str) else TrajKind(kind).name
        lines.extend(["", f"### {name}", "",
                      *_comparison(labels, [g["results"][i] for g in groups])])
    if model is not None:
        lines.extend(["", render_diagnostics(model)])
    if trials is not None:
        lines.extend(["", *_trial_summary(trials)])
    lines.extend(["", f"## Selected group — {selected['label']}", "",
                  "Tunable fields inside the gimbal `param` mapping in `User/helm_auto.yaml`.", "",
                  "```yaml", render_helm_yaml_snippet(selected["params"]).rstrip(), "```", ""])
    return "\n".join(lines)
