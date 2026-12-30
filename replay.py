"""Offline only. Historical captures cannot produce deployable parameters."""
import csv
import json
import math
import zlib
from pathlib import Path

from identify import decode, fit_candidates


def archive_summary(folder):
    source = json.loads((folder/"summary.json").read_bytes())
    reference = source["mechanical_reference_inertia_kg_m2"]
    rows = []
    for key in ("best_inertia_candidate", "joint_parameter_candidate"):
        item = source[key]
        path = folder/item["report"]
        report = json.loads(path.read_bytes())
        meta = json.loads(path.with_name(path.name.replace(".fit.", ".metadata.")).read_bytes())
        fit, = [f for f in report["fits"][item["input"]]
                if f["window_s"] == item["window_s"] and f["available"]]
        if meta["status"] != 2 or fit["J_kg_m2"] != item["J_kg_m2"]:
            raise ValueError("archived result mismatch")
        delta = fit["J_kg_m2"] - reference
        if "relative_difference_percent" in item and not math.isclose(
                100*delta/reference, item["relative_difference_percent"]):
            raise ValueError("reference difference mismatch")
        rows.append(dict(report=path.name, source=item["input"], samples=meta["count"],
                         delta_percent=100*delta/reference, fit=fit))
    return dict(kind="historical reports only", raw_available=False, results=rows)


def replay(path, axis, units, legacy=None):
    import numpy as np
    path = Path(path)
    if axis not in ("pitch", "yaw"):
        raise ValueError("axis required")
    if path.suffix == ".bin":
        if units != "current-nm" or axis != "yaw":
            raise ValueError("standalone sample requires yaw and current-nm provenance")
        rows, meta = decode(path.read_bytes())
        if meta["status"] not in (None, 2):
            raise ValueError("incomplete capture")
        if meta.get("test_mode") == "friction-sweep":
            from friction_fit import fit_friction
            result = fit_friction(rows, meta)
        else:
            result = fit_candidates(rows, meta)
        return dict(kind="standalone", metadata=meta, fit=result, crc="not recorded",
                    feedback="current-derived estimate", deployable=False)
    if units not in ("legacy-voltage", "feedback-estimate"):
        raise ValueError("unknown legacy command domain")
    if path.suffix == ".npz" and legacy:
        with np.load(path, allow_pickle=False) as d:
            if d["frames"].dtype != legacy.SAMPLE or d["frames"].ndim != 1:
                raise ValueError("not GIMT v2")
            raw = d["frames"].tobytes()
            data = legacy.decode(raw, int(d["crc32"]), int(d["decim"]))
            if data["gaps"].size:
                raise ValueError("sequence gap")
            if "axis" in d and str(d["axis"]) != axis:
                raise ValueError("axis mismatch")
            t = data["t_us"]
            f = data["frames"]
            if any(not np.isfinite(f[k]).all() for k in f.dtype.names):
                raise ValueError("invalid sample")
            crc = zlib.crc32(raw)
            projection = "raw body gyro"
    elif path.suffix == ".csv":
        with path.open(encoding="utf-8-sig", newline="") as stream:
            reader = csv.reader(stream)
            if next(reader, []) != "t_us active pit yaw gyro_pit gyro_yaw u_pit u_yaw".split():
                raise ValueError("unknown CSV schema")
            a = np.asarray(list(reader), dtype=float)
            if a.ndim != 2 or a.shape[1] != 8 or not np.isfinite(a).all():
                raise ValueError("invalid CSV sample")
            t = a[:, 0]
            crc = "missing, sequence unavailable"
            projection = "gyro_yaw already projected"
    else:
        raise ValueError("unsupported format or missing offline GIMT reader")
    intervals = np.diff(t.astype(float))
    if not intervals.size or intervals.min() <= 0 or intervals.max() > 3*np.median(intervals):
        raise ValueError("invalid time interval")
    return dict(kind="GIMT v2 diagnostics only", samples=len(t), crc=crc, axis=axis,
                domain=units, projection=projection, median_us=float(np.median(intervals)),
                deployable=False)
