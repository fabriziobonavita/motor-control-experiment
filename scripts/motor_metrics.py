#!/usr/bin/env python3
"""
motor_metrics.py

Compute performance metrics from motor PI/PID CSV logs.

Expected columns:
time_ms,dt_ms,dp,target,rpmRaw,rpmFilt,error,pwm,integrator,enabled

Outputs:
- <run>_metrics.csv
- <run>_metrics.json
- <run>_annotated.png

Usage:
  python motor_metrics.py runs/run_10_step_response.csv
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass, asdict
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


@dataclass
class StepMetrics:
    step_index: int
    t_step_s: float
    from_target: float
    to_target: float
    delta_target: float

    rise_time_s: Optional[float]          # 10% -> 90%
    peak_rpm: Optional[float]
    overshoot_pct: Optional[float]        # relative to final target
    settling_time_s: Optional[float]      # time to enter & stay within band
    steady_state_rpm: Optional[float]     # mean over last 10% of segment
    steady_state_error: Optional[float]   # to_target - steady_state_rpm


def first_time_crossing(t: np.ndarray, y: np.ndarray, level: float, direction: str) -> Optional[float]:
    """
    Return first time where y crosses 'level' in given direction.
    direction: 'up' or 'down'
    """
    if len(y) < 2:
        return None

    if direction == "up":
        mask = (y[:-1] < level) & (y[1:] >= level)
    else:
        mask = (y[:-1] > level) & (y[1:] <= level)

    idx = np.where(mask)[0]
    if idx.size == 0:
        return None

    i = int(idx[0])
    # Linear interpolate between points i and i+1
    t0, t1 = t[i], t[i + 1]
    y0, y1 = y[i], y[i + 1]
    if y1 == y0:
        return float(t1)
    alpha = (level - y0) / (y1 - y0)
    return float(t0 + alpha * (t1 - t0))


def settling_time(t: np.ndarray, y: np.ndarray, target: float, band_frac: float = 0.02) -> Optional[float]:
    """
    Settling time: first time after which y stays within ±band around target until end of segment.
    """
    if len(y) < 5:
        return None
    band = band_frac * abs(target) if target != 0 else band_frac * max(1.0, np.max(np.abs(y)))
    lo, hi = target - band, target + band
    within = (y >= lo) & (y <= hi)
    if not np.any(within):
        return None

    # Find first index j such that all samples from j..end are within band
    for j in range(len(y)):
        if within[j] and np.all(within[j:]):
            return float(t[j] - t[0])
    return None


def detect_steps(df: pd.DataFrame, min_step: float = 1e-6) -> List[int]:
    """
    Return indices where target changes (start of new step segment).
    """
    target = df["target"].to_numpy()
    changes = np.where(np.abs(np.diff(target)) > min_step)[0] + 1
    return changes.tolist()


def compute_step_metrics(
    df: pd.DataFrame,
    band_frac: float = 0.02,
    tail_frac: float = 0.10,
    min_segment_s: float = 0.8,
) -> List[StepMetrics]:
    """
    Compute metrics for each target step.
    """
    df = df.copy()
    df["t_s"] = df["time_ms"] / 1000.0

    step_idxs = detect_steps(df)
    if not step_idxs:
        return []

    # Segment boundaries: from each step_idx to next step_idx (or end)
    boundaries = step_idxs + [len(df)]
    metrics: List[StepMetrics] = []

    for k, start in enumerate(step_idxs):
        end = boundaries[k + 1]
        seg = df.iloc[start:end].copy()
        if seg.empty:
            continue

        t = seg["t_s"].to_numpy()
        y = seg["rpmFilt"].to_numpy()

        # We define the "from" target as target just before the step
        from_target = float(df.iloc[start - 1]["target"]) if start > 0 else float(seg.iloc[0]["target"])
        to_target = float(seg.iloc[0]["target"])
        delta = to_target - from_target

        # Skip tiny steps
        if abs(delta) < 1e-6:
            continue

        # Require minimum segment length (otherwise metrics are meaningless)
        if (t[-1] - t[0]) < min_segment_s:
            continue

        # Rise time (10% -> 90% toward the new target)
        # Define levels relative to from->to direction
        y10 = from_target + 0.1 * delta
        y90 = from_target + 0.9 * delta
        direction = "up" if delta > 0 else "down"

        t10 = first_time_crossing(t, y, y10, direction=direction)
        t90 = first_time_crossing(t, y, y90, direction=direction)
        rise = None if (t10 is None or t90 is None) else float(t90 - t10)

        # Peak + overshoot
        peak = float(np.max(y)) if delta > 0 else float(np.min(y))
        if to_target != 0:
            if delta > 0:
                overshoot = max(0.0, (peak - to_target) / abs(to_target) * 100.0)
            else:
                overshoot = max(0.0, (to_target - peak) / abs(to_target) * 100.0)
        else:
            overshoot = None

        # Settling time (relative to segment start)
        st = settling_time(t, y, to_target, band_frac=band_frac)

        # Steady-state (mean of last tail_frac of segment)
        tail_n = max(3, int(len(seg) * tail_frac))
        tail = y[-tail_n:]
        ss_rpm = float(np.mean(tail))
        ss_err = float(to_target - ss_rpm)

        metrics.append(
            StepMetrics(
                step_index=k + 1,
                t_step_s=float(t[0]),
                from_target=from_target,
                to_target=to_target,
                delta_target=float(delta),
                rise_time_s=rise,
                peak_rpm=peak,
                overshoot_pct=float(overshoot) if overshoot is not None else None,
                settling_time_s=st,
                steady_state_rpm=ss_rpm,
                steady_state_error=ss_err,
            )
        )

    return metrics


def save_metrics(base: Path, metrics: List[StepMetrics]) -> Tuple[Path, Path]:
    out_csv = base.with_name(base.stem + "_metrics.csv")
    out_json = base.with_name(base.stem + "_metrics.json")

    rows = [asdict(m) for m in metrics]
    pd.DataFrame(rows).to_csv(out_csv, index=False)

    with out_json.open("w", encoding="utf-8") as f:
        json.dump({"metrics": rows}, f, indent=2)

    return out_csv, out_json


def plot_annotated(df: pd.DataFrame, base: Path, metrics: List[StepMetrics], band_frac: float = 0.02) -> Path:
    df = df.copy()
    df["t_s"] = df["time_ms"] / 1000.0

    t = df["t_s"].to_numpy()
    rpm = df["rpmFilt"].to_numpy()
    target = df["target"].to_numpy()

    fig, ax = plt.subplots()
    ax.plot(t, rpm, label="RPM (filtered)")
    ax.plot(t, target, "--", label="Target")

    # annotate each step with rise/settling markers if available
    for m in metrics:
        ax.axvline(m.t_step_s, linestyle=":", linewidth=1)
        # Settling band for this step (visual aid)
        band = band_frac * abs(m.to_target) if m.to_target != 0 else 0
        if band > 0:
            ax.hlines([m.to_target - band, m.to_target + band],
                      xmin=m.t_step_s, xmax=t[-1],
                      linestyles=":", linewidth=0.8)

        # mark peak point (approx)
        # We'll find closest sample time to the peak within the segment
        # Not perfect but good enough for video/plot.
    ax.set_title(base.stem.replace("_", " "))
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("RPM")
    ax.grid(True)
    ax.legend()

    out_png = base.with_name(base.stem + "_annotated.png")
    fig.savefig(out_png, dpi=180)
    plt.close(fig)
    return out_png


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", type=Path)
    ap.add_argument("--band", type=float, default=0.02, help="Settling band fraction (default 0.02 = ±2%)")
    args = ap.parse_args()

    df = pd.read_csv(args.csv, comment="#")
    # Basic sanity
    required = {"time_ms", "target", "rpmFilt"}
    missing = required - set(df.columns)
    if missing:
        raise SystemExit(f"Missing required columns: {sorted(missing)}")

    metrics = compute_step_metrics(df, band_frac=args.band)

    out_csv, out_json = save_metrics(args.csv, metrics)
    out_png = plot_annotated(df, args.csv, metrics, band_frac=args.band)

    print(f"Wrote: {out_csv}")
    print(f"Wrote: {out_json}")
    print(f"Wrote: {out_png}")

    # Print a small summary table
    if metrics:
        summary = pd.DataFrame([asdict(m) for m in metrics])[
            ["step_index", "from_target", "to_target", "rise_time_s", "overshoot_pct", "settling_time_s", "steady_state_error"]
        ]
        print("\nSummary:")
        print(summary.to_string(index=False))
    else:
        print("No steps detected (target didn't change).")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
