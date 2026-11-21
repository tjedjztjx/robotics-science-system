"""Stop-response analysis for Motors_StopTrials / Motors_StopPilot data.

Usage (one or more measurement folders, each holding the 7-column CSV and,
optionally, the events.log written by the capture program):

    python stop_analysis.py ../measurements/20261022_pwm080 ../measurements/20261022_pwm120

Outputs go to ./stop_analysis_output (or --out DIR):
    stop_summary.csv          one row per trial and wheel
    stop_group_summary.csv    mean / std / n per PWM and wheel
    01_coast_vs_speed.png     counts added after the stop request vs pre-stop speed
    02_aligned_speed.png      wheel speed around the stop request, every trial overlaid

Definitions (all from the recorded snapshots, nothing smoothed):
    stop row         first snapshot whose requested PWM is 0 after the drive phase;
                     the controller sends STOP and samples in the same update.
    pre-stop speed   counts gained over the last PRE_WINDOW_MS before the stop row,
                     divided by the measured elapsed time (counts/s).
    coast counts     final cumulative count minus the count at the stop row.
    last change      time from the stop row to the last snapshot whose count still
                     changed (ms). With ~10 ms sampling this is quantised to ~10 ms.
    coast samples    number of snapshot intervals after the stop row with a count change.
                     Two or fewer means the transient is at the limit of resolution.
"""

import argparse
import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

CSV_NAME = "motor_exercise02_encoder_snapshots.csv"
PRE_WINDOW_MS = 500
MIN_AFTER_STOP_MS = 1500
WHEELS = {"left": "left_encoder_count", "right": "right_encoder_count"}
PWM_COLS = {"left": "requested_left_pwm", "right": "requested_right_pwm"}
STYLE = {"left": dict(color="#2a78d6", marker="o"), "right": dict(color="#eb6834", marker="s")}


def read_trial_status(folder):
    """Return {trial_num: status} from events.log, e.g. COMPLETE / ABORTED / FAULT."""
    status = {}
    log = folder / "events.log"
    if log.exists():
        for line in log.read_text(errors="replace").splitlines():
            m = re.match(r"#TRIAL_END,(\d+),(\w+)", line.strip())
            if m:
                status[int(m.group(1))] = m.group(2)
    return status


def read_team(folder):
    log = folder / "events.log"
    if log.exists():
        m = re.search(r"team=([^,\s]+)", log.read_text(errors="replace"))
        if m:
            return m.group(1)
    return "not_recorded"


def analyse_trial(df):
    """Return per-wheel metrics for one trial, or None with a reason."""
    df = df.sort_values("sample_num").reset_index(drop=True)
    moving = (df["requested_left_pwm"] != 0) | (df["requested_right_pwm"] != 0)
    if not moving.any():
        return None, "no drive phase"
    last_moving = moving[moving].index.max()
    stop_idx = last_moving + 1
    if stop_idx >= len(df):
        return None, "no rows after stop"
    t = df["timestamp_ms"]
    t_stop = t[stop_idx]
    if t.iloc[-1] - t_stop < MIN_AFTER_STOP_MS:
        return None, "after-stop record too short"

    pre = df[(t <= t_stop) & (t >= t_stop - PRE_WINDOW_MS)]
    rows = []
    for wheel, col in WHEELS.items():
        c = df[col]
        pwm = int(df.loc[last_moving, PWM_COLS[wheel]])
        dt_pre = (pre["timestamp_ms"].iloc[-1] - pre["timestamp_ms"].iloc[0]) / 1000.0
        speed = (pre[col].iloc[-1] - pre[col].iloc[0]) / dt_pre if dt_pre > 0 else float("nan")
        after = df.loc[stop_idx:]
        changed = after[col].diff().fillna(0) != 0
        last_change_ms = (after.loc[changed, "timestamp_ms"].max() - t_stop) if changed.any() else 0
        rows.append(dict(
            wheel=wheel,
            pwm=pwm,
            pre_stop_speed_cps=round(speed, 1),
            coast_counts=int(c.iloc[-1] - c[stop_idx]),
            last_change_ms=int(last_change_ms),
            coast_samples=int(changed.sum()),
            stop_timestamp_ms=int(t_stop),
            median_dt_ms=float(t.diff().median()),
        ))
    return rows, df.assign(t_rel_ms=t - t_stop)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folders", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, default=Path("stop_analysis_output"))
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    summary, traces = [], []
    for folder in args.folders:
        csv = folder / CSV_NAME
        if not csv.exists():
            print(f"skip {folder}: no {CSV_NAME}")
            continue
        data = pd.read_csv(csv)
        status = read_trial_status(folder)
        team = read_team(folder)
        for trial, df in data.groupby("trial_num"):
            st = status.get(int(trial), "unknown")
            if st not in ("COMPLETE", "unknown"):
                print(f"skip {folder.name} trial {trial}: {st}")
                continue
            rows, extra = analyse_trial(df)
            if rows is None:
                print(f"skip {folder.name} trial {trial}: {extra}")
                continue
            for r in rows:
                summary.append(dict(folder=folder.name, trial_num=int(trial), team=team, status=st, **r))
            traces.append((folder.name, int(trial), extra))

    if not summary:
        print("No usable trials found.")
        return
    s = pd.DataFrame(summary)
    s.to_csv(args.out / "stop_summary.csv", index=False)
    g = (s.groupby(["pwm", "wheel"])
           .agg(n=("coast_counts", "size"),
                speed_mean=("pre_stop_speed_cps", "mean"), speed_std=("pre_stop_speed_cps", "std"),
                coast_mean=("coast_counts", "mean"), coast_std=("coast_counts", "std"),
                coast_min=("coast_counts", "min"), coast_max=("coast_counts", "max"),
                last_change_mean=("last_change_ms", "mean"), last_change_std=("last_change_ms", "std"),
                coast_samples_min=("coast_samples", "min"))
           .round(2).reset_index())
    g.to_csv(args.out / "stop_group_summary.csv", index=False)
    print(s.to_string(index=False))
    print()
    print(g.to_string(index=False))
    if (s["coast_samples"] <= 2).any():
        print("\nNOTE: some trials have <=2 changing samples after the stop; treat their "
              "timing as a detection limit, not a fitted time constant.")

    # Plot 1: coast counts against pre-stop speed, every trial shown.
    fig, ax = plt.subplots(figsize=(6.4, 4.2))
    for wheel, st in STYLE.items():
        d = s[s["wheel"] == wheel]
        ax.scatter(d["pre_stop_speed_cps"], d["coast_counts"], s=40, label=f"{wheel} wheel",
                   edgecolors="white", linewidths=1.5, **st)
    ax.set_xlabel("Wheel speed before stop request (counts/s)")
    ax.set_ylabel("Counts added after stop request")
    ax.set_title(f"Stop response, wheels clear (n = {len(s) // 2} trials)", loc="left", fontsize=11)
    ax.grid(alpha=0.25, linewidth=0.6)
    ax.set_ylim(bottom=0)
    ax.set_xlim(left=0)
    ax.legend(frameon=False)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    fig.tight_layout()
    fig.savefig(args.out / "01_coast_vs_speed.png", dpi=150)
    plt.close(fig)

    # Plot 2: per-interval wheel speed around the stop request, one panel per wheel.
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), sharey=True)
    for ax, (wheel, col) in zip(axes, WHEELS.items()):
        for _, _, df in traces:
            w = df[(df["t_rel_ms"] >= -200) & (df["t_rel_ms"] <= 300)]
            v = df[col].diff() / (df["timestamp_ms"].diff() / 1000.0)
            ax.plot(w["t_rel_ms"], v.loc[w.index], color=STYLE[wheel]["color"], alpha=0.45, linewidth=1.5)
        ax.axvline(0, color="#555555", linestyle="--", linewidth=1)
        ax.set_title(f"{wheel} wheel", loc="left", fontsize=11)
        ax.set_xlabel("Time from stop request (ms)")
        ax.grid(alpha=0.25, linewidth=0.6)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    axes[0].set_ylabel("Speed per sample interval (counts/s)")
    fig.suptitle("Wheel speed around the stop request (unsmoothed, every trial overlaid)", x=0.01, ha="left", fontsize=11)
    fig.tight_layout()
    fig.savefig(args.out / "02_aligned_speed.png", dpi=150)
    plt.close(fig)
    print(f"\nWrote results to {args.out.resolve()}")


if __name__ == "__main__":
    main()
