"""Re-run every analysis from the raw measurements and compare with the saved results.

Run from anywhere:
    python run_all_analysis.py            # re-run everything, compare, print a table
    python run_all_analysis.py --only linestop_floor interleaved

Nothing in measurements/ or in the saved analysis folders is modified. Fresh outputs go to
    <course folder>/_repro/<step name>/
(deleted and rebuilt on every run; safe to delete by hand). Scripts that write to a fixed
folder (interleaved_fit.py, edge_profile_analysis.py) are run on a temporary copy of their
sketch folder's analysis/ and measurements/ CSVs, so the saved outputs stay untouched.

Exit code 0 = every saved CSV was reproduced within tolerance.
"""
import argparse
import shutil
import subprocess
import sys
from pathlib import Path

import pandas as pd

ROOT = Path(__file__).resolve().parent
REPRO = ROOT / "_repro"
PY = sys.executable
TOL = 1e-6


def m(sketch, *names):
    return [str(ROOT / sketch / "measurements" / n) for n in names]


# name, script, arguments (before --out), saved output folder, CSVs to compare
STEPS = [
    ("stop_airborne_1021", "Motors_StopTrials/analysis/stop_analysis.py",
     m("Motors_StopTrials", "20261021_pwm080", "20261021_pwm120", "20261021_pwm160"),
     "Motors_StopTrials/analysis/stop_analysis_output",
     ["stop_summary.csv", "stop_group_summary.csv"]),
    ("stop_models_1021", "Motors_StopTrials/analysis/stop_models.py",
     m("Motors_StopTrials", "20261021_pwm080", "20261021_pwm120", "20261021_pwm160")
     + ["--fit-pwm", "80", "160", "--test-pwm", "120"],
     "Motors_StopTrials/analysis/stop_analysis_output",
     ["stop_model_fits.csv"]),
    ("stop_extrapolation_1022", "Motors_StopTrials/analysis/stop_extrapolate.py",
     m("Motors_StopTrials", "20261022_pwm060_b", "20261022_pwm200_b", "20261022_pwm120_rev"),
     "Motors_StopTrials/analysis/stop_analysis_output_20261022",
     ["stop_extrapolation.csv"]),
    ("step_080_160", "Motors_StepResponse/analysis/step_analysis.py",
     m("Motors_StepResponse", "20261022_step_080_160"),
     "Motors_StepResponse/analysis/step_analysis_output", ["step_summary.csv"]),
    ("step_160_080", "Motors_StepResponse/analysis/step_analysis.py",
     m("Motors_StepResponse", "20261022_step_160_080"),
     "Motors_StepResponse/analysis/step_analysis_output_160_080", ["step_summary.csv"]),
    ("step_models", "Motors_StepResponse/analysis/step_models.py",
     m("Motors_StepResponse", "20261022_step_080_160", "20261022_step_160_080")
     + ["--fit", "80-160", "--test", "160-80"],
     "Motors_StepResponse/analysis/step_analysis_output", ["step_model_fits.csv"]),
    ("sweep", "Motors_StepResponse/analysis/sweep_analysis.py",
     m("Motors_StepResponse", "20261022_sweep"),
     "Motors_StepResponse/analysis/sweep_analysis_output", ["sweep_summary.csv"]),
    ("linestop_floor", "LineStop/analysis/linestop_analysis.py",
     m("LineStop", "20261105_line_pwm080_batch02", "20261105_line_pwm160", "20261105_line_pwm120"),
     "LineStop/analysis/review_20261105",
     ["linestop_summary.csv", "linestop_group_summary.csv"]),
    ("linestop_floor_fit", "LineStop/analysis/floor_fit.py",
     m("LineStop", "20261105_line_pwm080_batch02", "20261105_line_pwm160")
     + ["--test"] + m("LineStop", "20261105_line_pwm120"),
     "LineStop/analysis/review_20261105",
     ["floor_fit_params.csv", "floor_fit_results.csv"]),
    ("linestop_xue", "LineStop/analysis/linestop_analysis.py",
     m("LineStop_XueCar", "20261105_line_pwm080", "20261105_line_pwm160"),
     "LineStop_XueCar/analysis/review_20261105",
     ["linestop_summary.csv", "linestop_group_summary.csv"]),
    ("interleaved", "LineStop/analysis/linestop_analysis.py",
     m("LineStop_Interleaved", "20261105_interleaved"),
     "LineStop_Interleaved/analysis/output",
     ["linestop_summary.csv", "linestop_group_summary.csv"]),
]

# scripts with fixed input/output folders: (name, sketch, script, output subfolder, CSVs)
FIXED = [
    ("interleaved_fit", "LineStop_Interleaved", "analysis/interleaved_fit.py", "analysis/output",
     ["fit_params.csv", "encoder_check.csv"]),
    ("edge_profile", "Reflectance_EdgeProfile", "analysis/edge_profile_analysis.py",
     "analysis/edge_profile_output",
     ["record_means.csv", "mean_profile.csv", "threshold_crossing.csv", "check_points.csv"]),
]


def compare(saved, fresh):
    if not saved.exists():
        return "NO SAVED FILE"
    if not fresh.exists():
        return "NOT PRODUCED"
    a, b = pd.read_csv(saved), pd.read_csv(fresh)
    if list(a.columns) != list(b.columns) or len(a) != len(b):
        return f"SHAPE DIFFERS saved {a.shape} fresh {b.shape}"
    worst = 0.0
    for c in a.columns:
        if pd.api.types.is_bool_dtype(a[c]) or pd.api.types.is_bool_dtype(b[c]):
            if not a[c].astype(str).equals(b[c].astype(str)):
                return f"DIFFERS in column {c}"
        elif pd.api.types.is_numeric_dtype(a[c]) and pd.api.types.is_numeric_dtype(b[c]):
            d = (a[c] - b[c]).abs()
            scale = a[c].abs().clip(lower=1.0)
            v = (d / scale).max(skipna=True)
            worst = max(worst, 0.0 if pd.isna(v) else float(v))
            if (a[c].isna() != b[c].isna()).any():
                return f"DIFFERS (missing values) in {c}"
        elif not a[c].astype(str).equals(b[c].astype(str)):
            return f"DIFFERS in column {c}"
    return "same" if worst <= TOL else f"DIFFERS (max relative difference {worst:.3g})"


def run(cmd, cwd):
    r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    return r.returncode, (r.stdout + r.stderr).strip().splitlines()[-3:]


def copy_csv_tree(src, dst):
    for p in src.rglob("*"):
        if p.is_file() and p.suffix.lower() in (".csv", ".py", ".log") and p.name != "serial_raw.log" \
                and "build" not in p.parts and "__pycache__" not in p.parts:
            q = dst / p.relative_to(src)
            q.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(p, q)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", nargs="*", help="step names to run (default: all)")
    args = ap.parse_args()
    if REPRO.exists():
        shutil.rmtree(REPRO)
    rows, bad = [], 0
    for name, script, a, saved_dir, csvs in STEPS:
        if args.only and name not in args.only:
            continue
        out = REPRO / name
        out.mkdir(parents=True)
        code, tail = run([PY, str(ROOT / script), *a, "--out", str(out)], cwd=out)
        for c in csvs:
            res = compare(ROOT / saved_dir / c, out / c) if code == 0 else "SCRIPT FAILED: " + " | ".join(tail)
            bad += res != "same"
            rows.append((name, f"{saved_dir}/{c}", res))
    for name, sketch, script, sub, csvs in FIXED:
        if args.only and name not in args.only:
            continue
        work = REPRO / name / sketch
        copy_csv_tree(ROOT / sketch, work)
        for c in csvs:  # make sure a stale copy cannot pass as a fresh result
            (work / sub / c).unlink(missing_ok=True)
        code, tail = run([PY, str(work / script)], cwd=work)
        for c in csvs:
            res = compare(ROOT / sketch / sub / c, work / sub / c) if code == 0 else "SCRIPT FAILED: " + " | ".join(tail)
            bad += res != "same"
            rows.append((name, f"{sketch}/{sub}/{c}", res))
    w = max(len(r[1]) for r in rows)
    for name, f, res in rows:
        print(f"{name:26} {f:{w}}  {res}")
    print(f"\n{len(rows) - bad} of {len(rows)} saved result files reproduced; {bad} not.")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
