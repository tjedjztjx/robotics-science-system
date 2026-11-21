"""PWM-sweep analysis for Motors_StepResponse (TEST_MODE = MODE_SWEEP): deadband and
saturation (motors Exercises 03/04).

Usage (one or more capture folders, each with step_response_snapshots.csv and events.log):

    python sweep_analysis.py ../measurements/20261022_sweep

Outputs (in --out, default ./sweep_analysis_output):
    sweep_levels.csv    one row per sweep, level and wheel (settled speed, sustained flag)
    sweep_summary.csv   mean +- std per PWM and wheel over repeated sweeps
    06_sweep.png        settled speed vs PWM per wheel (every sweep + mean +- std)

Definitions (from raw snapshots; nothing smoothed):
    settled speed   counts gained over the last SETTLE_WINDOW_MS of the RUN phase, divided by
                    the measured elapsed time between the first and last row in that window.
    sustained       the wheel gained at least SUSTAIN_MIN_COUNTS in EACH half of that window
                    (separates continued rotation from a start-up twitch).
    deadband        reported as an interval (a, b]: a = highest tested level below b at which no
                    sweep showed sustained motion, b = lowest level at which every sweep did.
    saturation      slope between neighbouring mean speeds (counts/s per PWM). The plateau starts
                    in the first segment from which every later slope stays below
                    SAT_FRACTION x the largest slope; otherwise "not reached in tested range".
                    The highest speed alone is not evidence of saturation.
"""

import argparse
import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

CSV_NAME = "step_response_snapshots.csv"
SETTLE_WINDOW_MS = 1000
SUSTAIN_MIN_COUNTS = 2
SAT_FRACTION = 0.2
WHEELS = {"left": "left_encoder_count", "right": "right_encoder_count"}
WHEEL_COLOURS = {"left": "#2a78d6", "right": "#eb6834"}


def read_events(folder):
    """Return ({trial: status}, [(trial, level_index, pwm, t_start)])."""
    status, levels = {}, []
    log = folder / "events.log"
    if log.exists():
        for line in log.read_text(errors="replace").splitlines():
            line = line.strip()
            m = re.match(r"#LEVEL,(\d+),(\d+),(-?\d+),(\d+)", line)
            if m:
                levels.append(tuple(int(v) for v in m.groups()))
            m = re.match(r"#TRIAL_END,(\d+),(\w+)", line)
            if m:
                status[int(m.group(1))] = m.group(2)
    return status, levels


def deadband_interval(table):
    """table: rows for one wheel with pwm, all_sustained, none_sustained."""
    moving = table[table["all_sustained"]]
    if moving.empty:
        return None, None
    b = moving["pwm"].min()
    still = table[(table["pwm"] < b) & table["none_sustained"]]
    a = still["pwm"].max() if len(still) else None
    return a, b


def saturation_interval(table, deadband_upper):
    t = table[table["pwm"] >= (deadband_upper or 0)].sort_values("pwm")
    p, v = t["pwm"].to_numpy(), t["speed_mean"].to_numpy()
    if len(p) < 3:
        return None, None, []
    slopes = np.diff(v) / np.diff(p)
    flat = slopes < SAT_FRACTION * slopes.max()
    for k in range(len(slopes)):
        if flat[k:].all():
            return int(p[k]), int(p[k + 1]), slopes
    return None, None, slopes


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, default=Path("sweep_analysis_output"))
    args = parser.parse_args()
    rows = []
    for folder in args.folders:
        df = pd.read_csv(folder / CSV_NAME)
        status, levels = read_events(folder)
        for trial, idx, pwm, t_start in levels:
            if status.get(trial) != "COMPLETE":
                continue
            g = df[df["trial_num"] == trial].sort_values("sample_num")
            # RUN rows of this level: from its start until the next phase change.
            after = g[g["timestamp_ms"] >= t_start]
            run = after[after["phase"] == "RUN"]
            end = after.index[after["phase"] != "RUN"]
            if len(end):
                run = run[run.index < end[0]]
            if len(run) < 4:
                continue
            t_end = run["timestamp_ms"].iloc[-1]
            w = run[run["timestamp_ms"] >= t_end - SETTLE_WINDOW_MS]
            half = len(w) // 2
            for wheel, col in WHEELS.items():
                dt = (w["timestamp_ms"].iloc[-1] - w["timestamp_ms"].iloc[0]) / 1000
                gained = w[col].iloc[-1] - w[col].iloc[0]
                first = w[col].iloc[half] - w[col].iloc[0]
                second = w[col].iloc[-1] - w[col].iloc[half]
                rows.append(dict(folder=folder.name, trial_num=trial, level_index=idx, pwm=pwm,
                                 wheel=wheel, window_rows=len(w), window_ms=int(dt * 1000),
                                 settled_speed_cps=round(gained / dt, 1),
                                 sustained=bool(first >= SUSTAIN_MIN_COUNTS
                                                and second >= SUSTAIN_MIN_COUNTS)))
    levels = pd.DataFrame(rows)
    args.out.mkdir(parents=True, exist_ok=True)
    levels.to_csv(args.out / "sweep_levels.csv", index=False)
    summary = (levels.groupby(["wheel", "pwm"])
               .agg(n_sweeps=("settled_speed_cps", "size"),
                    speed_mean=("settled_speed_cps", "mean"),
                    speed_std=("settled_speed_cps", "std"),
                    all_sustained=("sustained", "all"),
                    none_sustained=("sustained", lambda s: not s.any()))
               .reset_index())
    summary.round(1).to_csv(args.out / "sweep_summary.csv", index=False)
    with pd.option_context("display.width", 200, "display.max_rows", 200):
        print(summary.round(1).to_string(index=False))
    print()
    for wheel in WHEELS:
        t = summary[summary["wheel"] == wheel]
        a, b = deadband_interval(t)
        lo, hi, slopes = saturation_interval(t, b)
        db = f"({a}, {b}]" if b is not None else "no sustained motion at any level"
        sat = f"({lo}, {hi}]" if lo is not None else "not reached in tested range"
        print(f"{wheel}: deadband upper boundary in {db}; saturation onset in {sat}")
        if len(slopes):
            print(f"  slopes above deadband (counts/s per PWM): {np.round(slopes, 2).tolist()}")

    fig, ax = plt.subplots(figsize=(8, 5))
    for wheel in WHEELS:
        lv = levels[levels["wheel"] == wheel]
        ax.plot(lv["pwm"], lv["settled_speed_cps"], "o", ms=3, alpha=0.35,
                color=WHEEL_COLOURS[wheel])
        t = summary[summary["wheel"] == wheel]
        ax.errorbar(t["pwm"], t["speed_mean"], yerr=t["speed_std"].fillna(0), lw=1,
                    capsize=2, color=WHEEL_COLOURS[wheel],
                    label=f"{wheel} wheel (mean +- std, n = {int(t['n_sweeps'].max())} sweeps)")
    ax.set_xlabel("requested PWM (both wheels, forward)")
    ax.set_ylabel(f"settled speed, last {SETTLE_WINDOW_MS} ms (counts/s)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(args.out / "06_sweep.png", dpi=150)
    print(f"\nWrote results to {args.out.resolve()}")


if __name__ == "__main__":
    main()
