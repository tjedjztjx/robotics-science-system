"""Per-trial analysis for LineStop floor trials.

Usage (one or more capture folders, each holding linestop_snapshots.csv and
events.log written by LineStop/capture_trials.py):

    python linestop_analysis.py ../measurements/20261022_line_pwm080 --out linestop_analysis_output

Optional per folder: tape_measurements.csv with columns trial_num,tape_overshoot_mm
(the hand-measured distance past the line). It is merged into the summary; without
it the tape_overshoot_mm column is left empty for you to fill in.

Outputs (in --out, default ./linestop_analysis_output):
    linestop_summary.csv        one row per trial
    linestop_group_summary.csv  mean / std / n per drive PWM (COMPLETE trials only)

Definitions (from the recorded snapshots, nothing smoothed):
    detect channel      DNx that confirmed the line (#LINE_DETECTED).
    confirm delay       row time of confirm_sample minus row time of first_cross_sample (ms);
                        with CONFIRM_SAMPLES = 2 this is about one update interval.
    stop row            first snapshot with state STOPPING (zero PWM already requested).
    pre-stop speed      counts gained over the last PRE_WINDOW_MS before the stop row,
                        divided by the measured elapsed time (counts/s), per wheel.
    coast counts        final cumulative count minus the count at the stop row.
    coast mm            coast counts x MM_PER_COUNT (wheel travel, not body position;
                        wheel slip on the floor makes the two differ).
    first-cross to rest mm
                        final count minus the count at first_cross_sample, in mm: wheel
                        travel from the first black reading to rest. This is the quantity
                        closest to the tape-measured overshoot, if the tape is measured
                        from the line edge to the detecting sensor.
"""

import argparse
import math
import re
from pathlib import Path

import pandas as pd

CSV_NAME = "linestop_snapshots.csv"
WHEEL_RADIUS_MM = 16.0          # OdometryModel_c default
COUNTS_PER_REV = 358.3          # OdometryModel_c default
MM_PER_COUNT = 2 * math.pi * WHEEL_RADIUS_MM / COUNTS_PER_REV
PRE_WINDOW_MS = 200             # drive phase can be short on the floor
WHEELS = {"left": "left_encoder_count", "right": "right_encoder_count"}


def read_events(folder):
    """Return {trial: info} from events.log: status, drive_pwm, team, detection fields."""
    trials = {}
    log = folder / "events.log"
    if not log.exists():
        return trials
    for line in log.read_text(errors="replace").splitlines():
        line = line.strip()
        m = re.match(r"#TRIAL_CONFIG,(\d+),.*?team=([^,]+).*?drive_pwm=(-?\d+)", line)
        if m:
            t = trials.setdefault(int(m.group(1)), {})
            t["team"], t["drive_pwm"] = m.group(2), int(m.group(3))
            t["thresholds"] = ";".join(re.findall(r"thr_dn\d=\d+", line))
            continue
        m = re.match(r"#LINE_DETECTED,(\d+),\d+,(DN\d),-?\d+,-?\d+,first_cross_sample=(\d+),"
                     r"first_cross_ts=\d+,confirm_sample=(\d+)", line)
        if m:
            t = trials.setdefault(int(m.group(1)), {})
            t["detect_channel"] = m.group(2)
            t["first_cross_sample"], t["confirm_sample"] = int(m.group(3)), int(m.group(4))
            continue
        m = re.match(r"#TRIAL_END,(\d+),(\w+)", line)
        if m:
            trials.setdefault(int(m.group(1)), {})["status"] = m.group(2)
    return trials


def read_tape(folder):
    path = folder / "tape_measurements.csv"
    if not path.exists():
        return {}
    tape = pd.read_csv(path)
    return dict(zip(tape["trial_num"], tape["tape_overshoot_mm"]))


def analyse_trial(df, info):
    """Return a dict of metrics for one trial (missing values left as None)."""
    df = df.sort_values("sample_num").reset_index(drop=True)
    row = {}
    t = df["timestamp_ms"]
    by_sample = df.set_index("sample_num")
    fc, cf = info.get("first_cross_sample"), info.get("confirm_sample")
    if fc is not None and cf is not None and fc in by_sample.index and cf in by_sample.index:
        row["confirm_delay_ms"] = int(by_sample.at[cf, "timestamp_ms"] - by_sample.at[fc, "timestamp_ms"])
    stopping = df.index[df["state"] == "STOPPING"]
    if len(stopping) == 0:
        row["note"] = "no STOPPING rows"
        return row
    s = stopping[0]
    t_stop = t[s]
    row["stop_timestamp_ms"] = int(t_stop)
    row["after_stop_ms"] = int(t.iloc[-1] - t_stop)
    pre = df[(t <= t_stop) & (t >= t_stop - PRE_WINDOW_MS) & (df["state"] != "BASELINE")]
    for wheel, col in WHEELS.items():
        if len(pre) >= 2 and pre["timestamp_ms"].iloc[-1] > pre["timestamp_ms"].iloc[0]:
            dt = (pre["timestamp_ms"].iloc[-1] - pre["timestamp_ms"].iloc[0]) / 1000
            row[f"{wheel}_pre_stop_speed_cps"] = round((pre[col].iloc[-1] - pre[col].iloc[0]) / dt, 1)
        coast = int(df[col].iloc[-1] - df.at[s, col])
        row[f"{wheel}_coast_counts"] = coast
        row[f"{wheel}_coast_mm"] = round(coast * MM_PER_COUNT, 1)
        if fc is not None and fc in by_sample.index:
            row[f"{wheel}_first_cross_to_rest_mm"] = round(
                (df[col].iloc[-1] - by_sample.at[fc, col]) * MM_PER_COUNT, 1)
    row["mean_coast_mm"] = round((row["left_coast_mm"] + row["right_coast_mm"]) / 2, 1)
    if "left_first_cross_to_rest_mm" in row:
        row["mean_first_cross_to_rest_mm"] = round(
            (row["left_first_cross_to_rest_mm"] + row["right_first_cross_to_rest_mm"]) / 2, 1)
    return row


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, default=Path("linestop_analysis_output"))
    args = parser.parse_args()
    rows = []
    for folder in args.folders:
        df = pd.read_csv(folder / CSV_NAME)
        events, tape = read_events(folder), read_tape(folder)
        for trial, g in df.groupby("trial_num"):
            info = events.get(trial, {})
            row = {"folder": folder.name, "trial_num": trial,
                   "team": info.get("team", "not_recorded"),
                   "status": info.get("status", "NO_TRIAL_END"),
                   "drive_pwm": info.get("drive_pwm"),
                   "thresholds": info.get("thresholds"),
                   "detect_channel": info.get("detect_channel")}
            row.update(analyse_trial(g, info))
            row["tape_overshoot_mm"] = tape.get(trial)
            rows.append(row)
    summary = pd.DataFrame(rows)
    args.out.mkdir(parents=True, exist_ok=True)
    summary.to_csv(args.out / "linestop_summary.csv", index=False)
    with pd.option_context("display.width", 250, "display.max_columns", None):
        print(summary.to_string(index=False))
    done = summary[summary["status"] == "COMPLETE"]
    if len(done):
        cols = [c for c in ["confirm_delay_ms", "left_coast_mm", "right_coast_mm", "mean_coast_mm",
                            "mean_first_cross_to_rest_mm", "tape_overshoot_mm"] if c in done]
        group = done.groupby("drive_pwm")[cols].agg(["count", "mean", "std"]).round(2)
        group.to_csv(args.out / "linestop_group_summary.csv")
        print()
        print(group.to_string())
    else:
        print("\nNo COMPLETE trials; group summary not written.")
    print(f"\nmm per count = {MM_PER_COUNT:.4f} (r = {WHEEL_RADIUS_MM} mm, {COUNTS_PER_REV} counts/rev)")
    print(f"Wrote results to {args.out.resolve()}")


if __name__ == "__main__":
    main()
