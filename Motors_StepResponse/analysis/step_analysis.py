"""Step-response analysis for Motors_StepResponse (TEST_MODE = MODE_STEP).

Usage (one or more capture folders, each with step_response_snapshots.csv and events.log):

    python step_analysis.py ../measurements/20261022_step_080_160 ../measurements/20261022_step_160_080

Outputs (in --out, default ./step_analysis_output):
    step_summary.csv        one row per trial and wheel: omega0, omega_inf, with the
                            interval and number of rows each was estimated from
    step_aligned_speeds.csv every interval speed, aligned at t_step (for model fitting)
    05_step_traces.png      unsmoothed speed vs time since the step, every trial drawn
                            individually; the mean per transition is drawn on top

Definitions (from raw snapshots; nothing smoothed):
    t_step      timestamp in #STEP_EVENT (time the U1 request was sent).
    speed       (n_k - n_{k-1}) / (t_k - t_{k-1}) over each measured interval (counts/s),
                plotted at the interval midpoint.
    omega0      counts gained over the last HOLD_WINDOW_MS of INITIAL_HOLD divided by the
                measured elapsed time between the first and last row in that window.
    omega_inf   the same over the last HOLD_WINDOW_MS of FINAL_HOLD.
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
HOLD_WINDOW_MS = 1000
WHEELS = {"left": "left_encoder_count", "right": "right_encoder_count"}
WHEEL_COLOURS = {"left": "#2a78d6", "right": "#eb6834"}


def read_events(folder):
    """Return {trial: {t_step, u0, u1, status, team}} from events.log."""
    trials = {}
    log = folder / "events.log"
    if not log.exists():
        return trials
    for line in log.read_text(errors="replace").splitlines():
        line = line.strip()
        m = re.match(r"#STEP_EVENT,(\d+),(\d+),(-?\d+),(-?\d+)", line)
        if m:
            trials.setdefault(int(m.group(1)), {}).update(
                t_step=int(m.group(2)), u0=int(m.group(3)), u1=int(m.group(4)))
        m = re.match(r"#TRIAL_CONFIG,(\d+),.*?team=([^,]+)", line)
        if m:
            trials.setdefault(int(m.group(1)), {})["team"] = m.group(2)
        m = re.match(r"#TRIAL_END,(\d+),(\w+)", line)
        if m:
            trials.setdefault(int(m.group(1)), {})["status"] = m.group(2)
    return trials


def hold_speed(g, phase, col):
    """Speed over the last HOLD_WINDOW_MS of a phase: (speed, t_from, t_to, n_rows)."""
    rows = g[g["phase"] == phase]
    if len(rows) < 2:
        return None, None, None, 0
    t_end = rows["timestamp_ms"].iloc[-1]
    w = rows[rows["timestamp_ms"] >= t_end - HOLD_WINDOW_MS]
    t0, t1 = w["timestamp_ms"].iloc[0], w["timestamp_ms"].iloc[-1]
    speed = (w[col].iloc[-1] - w[col].iloc[0]) / ((t1 - t0) / 1000)
    return round(speed, 1), int(t0), int(t1), len(w)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, default=Path("step_analysis_output"))
    args = parser.parse_args()
    summary, aligned = [], []
    for folder in args.folders:
        df = pd.read_csv(folder / CSV_NAME)
        events = read_events(folder)
        for trial, g in df.groupby("trial_num"):
            info = events.get(trial, {})
            if "t_step" not in info:
                print(f"skip {folder.name} trial {trial}: no #STEP_EVENT")
                continue
            g = g.sort_values("sample_num").reset_index(drop=True)
            t = g["timestamp_ms"].to_numpy()
            for wheel, col in WHEELS.items():
                n = g[col].to_numpy()
                w0, a0, b0, k0 = hold_speed(g, "INITIAL_HOLD", col)
                wi, ai, bi, ki = hold_speed(g, "FINAL_HOLD", col)
                summary.append(dict(
                    folder=folder.name, trial_num=trial, team=info.get("team", "not_recorded"),
                    status=info.get("status", "NO_TRIAL_END"), wheel=wheel,
                    u0=info["u0"], u1=info["u1"], t_step_ms=info["t_step"],
                    omega0_cps=w0, omega0_from_ms=a0, omega0_to_ms=b0, omega0_rows=k0,
                    omega_inf_cps=wi, omega_inf_from_ms=ai, omega_inf_to_ms=bi, omega_inf_rows=ki))
                for k in range(1, len(g)):
                    dt = t[k] - t[k - 1]
                    if dt <= 0:
                        continue
                    aligned.append(dict(
                        folder=folder.name, trial_num=trial, wheel=wheel,
                        transition=f"{info['u0']}->{info['u1']}",
                        status=info.get("status", "NO_TRIAL_END"), phase=g.at[k, "phase"],
                        t_from_step_ms=(t[k - 1] + t[k]) / 2 - info["t_step"],
                        interval_ms=int(dt), speed_cps=(n[k] - n[k - 1]) / (dt / 1000)))
    summary = pd.DataFrame(summary)
    aligned = pd.DataFrame(aligned)
    args.out.mkdir(parents=True, exist_ok=True)
    summary.to_csv(args.out / "step_summary.csv", index=False)
    aligned.to_csv(args.out / "step_aligned_speeds.csv", index=False)
    with pd.option_context("display.width", 250, "display.max_columns", None):
        print(summary.drop(columns=["team"]).to_string(index=False))
        done = summary[summary["status"] == "COMPLETE"]
        if len(done):
            print()
            print(done.groupby(["u0", "u1", "wheel"])[["omega0_cps", "omega_inf_cps"]]
                  .agg(["count", "mean", "std"]).round(1).to_string())

    transitions = list(dict.fromkeys(aligned["transition"]))
    fig, axes = plt.subplots(len(transitions), 2, figsize=(12, 4 * len(transitions)),
                             squeeze=False, sharex=True)
    for r, tr in enumerate(transitions):
        for c, wheel in enumerate(WHEELS):
            ax = axes[r][c]
            sub = aligned[(aligned["transition"] == tr) & (aligned["wheel"] == wheel)
                          & (aligned["status"] == "COMPLETE")]
            for (_, _), g in sub.groupby(["folder", "trial_num"]):
                ax.plot(g["t_from_step_ms"], g["speed_cps"], lw=0.6, alpha=0.5,
                        color=WHEEL_COLOURS[wheel])
            # Mean over trials at each interval index relative to the step.
            if len(sub):
                idx = sub.groupby(["folder", "trial_num"]).cumcount()
                mean = sub.assign(idx=idx).groupby("idx")[["t_from_step_ms", "speed_cps"]].mean()
                ax.plot(mean["t_from_step_ms"], mean["speed_cps"], lw=1.2, color="0.15",
                        label="mean of trials")
            ax.axvline(0, color="0.4", lw=0.8, ls=":")
            n_trials = sub.groupby(["folder", "trial_num"]).ngroups
            ax.set_title(f"{wheel} wheel, step {tr} ({n_trials} COMPLETE trials)")
            ax.set_ylabel("wheel speed (counts/s)")
            ax.grid(alpha=0.3)
        axes[r][1].legend(fontsize=8)
    for ax in axes[-1]:
        ax.set_xlabel("time since step request (ms)")
    fig.tight_layout()
    fig.savefig(args.out / "05_step_traces.png", dpi=150)
    print(f"\nWrote results to {args.out.resolve()}")


if __name__ == "__main__":
    main()
