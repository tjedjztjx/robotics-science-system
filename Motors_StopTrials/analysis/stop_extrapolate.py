"""Test the frozen delay + slew stop model outside its fit range (PWM 60, 200, -120).

Usage:
    python stop_extrapolate.py ../measurements/20261022_pwm060 ../measurements/20261022_pwm200 \
        ../measurements/20261022_pwm120_rev --out stop_analysis_output_20261022

Traces are loaded and aligned exactly as in stop_models.py (same stop row, same v0 window,
same raw interval speeds, same 0-500 ms window). stop_models.py assumes forward motion
(v0 > 0), so here every reverse trace is mirrored first: v0, the interval speeds and the
coast counts are multiplied by sign(v0), the model is applied to the magnitude, and the
results are reported in that mirrored (positive) frame, with the original direction kept in
the 'direction' column. stop_models.py itself is not changed.

The delay + slew parameters are NOT refitted. They are frozen from the 2026-10-21 fit on
PWM 80 + 160 (stop_analysis_output/stop_model_fits.csv) and passed with --left/--right.

Outputs (in --out; existing files are never overwritten):
    stop_extrapolation.csv          per PWM and wheel: n, mean v0, measured vs predicted
                                    coast counts, RMS speed residual, mean residual in
                                    early / late windows
    08_extrapolation_fits.png       mean measured trace per PWM with the frozen prediction,
                                    residuals underneath
"""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import stop_models as sm

RESID_WINDOWS_MS = [(0, 100), (100, 250), (250, 500)]


def mirrored(traces):
    out = []
    for tr in traces:
        s = 1.0 if tr["v0"] >= 0 else -1.0
        out.append(dict(tr, direction="forward" if s > 0 else "reverse",
                        v0=s * tr["v0"], v=s * tr["v"], coast=s * tr["coast"]))
    return out


def save(fig, path):
    if path.exists():
        print(f"not overwriting existing {path}")
    else:
        fig.savefig(path, dpi=150)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument("--left", nargs=2, type=float, default=[56.0, 6770.3],
                        metavar=("D_MS", "S_CPS2"), help="frozen left delay+slew parameters")
    parser.add_argument("--right", nargs=2, type=float, default=[53.0, 8378.1],
                        metavar=("D_MS", "S_CPS2"), help="frozen right delay+slew parameters")
    parser.add_argument("--out", type=Path, default=Path("stop_analysis_output_20261022"))
    args = parser.parse_args()
    params = {"left": (args.left[0] / 1000, args.left[1]),
              "right": (args.right[0] / 1000, args.right[1])}
    traces = mirrored(sm.load_traces(args.folders))
    args.out.mkdir(parents=True, exist_ok=True)

    rows = []
    for (pwm, wheel), _ in sorted({(tr["pwm"], tr["wheel"]): 0 for tr in traces}.items()):
        sub = [tr for tr in traces if tr["pwm"] == pwm and tr["wheel"] == wheel]
        p = params[wheel]
        r = sm.residuals("delay+slew", sub, p)
        tm = np.concatenate([(tr["t_a"] + tr["t_b"]) / 2 * 1000 for tr in sub])
        coast = np.array([tr["coast"] for tr in sub])
        pred = np.array([sm.total_counts("delay+slew", tr["v0"], p) for tr in sub])
        row = dict(pwm=pwm, wheel=wheel, direction=sub[0]["direction"], n_trials=len(sub),
                   v0_mean_cps=np.mean([tr["v0"] for tr in sub]),
                   coast_measured_mean=coast.mean(), coast_measured_std=coast.std(ddof=1),
                   coast_predicted_mean=pred.mean(),
                   coast_error_pct=100 * (pred.mean() - coast.mean()) / coast.mean(),
                   rms_cps=sm.rms(r))
        row.update({f"mean_resid_{a}_{b}ms": float(np.mean(r[(tm >= a) & (tm < b)]))
                    for a, b in RESID_WINDOWS_MS})
        rows.append(row)
    table = pd.DataFrame(rows)
    csv_path = args.out / "stop_extrapolation.csv"
    if csv_path.exists():
        print(f"not overwriting existing {csv_path}")
    else:
        table.to_csv(csv_path, index=False, float_format="%.1f")
    with pd.option_context("display.width", 250, "display.max_columns", None,
                           "display.float_format", "{:.1f}".format):
        print("Frozen delay+slew: left d=%.1f ms S=%.1f, right d=%.1f ms S=%.1f counts/s^2\n"
              % (*args.left, *args.right))
        print(table.to_string(index=False))

    pwms = sorted({tr["pwm"] for tr in traces})
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.5), sharex=True,
                             gridspec_kw=dict(height_ratios=[3, 1.3]))
    for j, wheel in enumerate(sm.WHEELS):
        ax, axr = axes[0, j], axes[1, j]
        for pwm in pwms:
            sub = [tr for tr in traces if tr["wheel"] == wheel and tr["pwm"] == pwm]
            tm, vm = sm.mean_trace(sub)
            _, pm = sm.mean_trace(sub, [sm.predicted_speeds("delay+slew", tr, params[wheel])
                                        for tr in sub])
            line, = ax.plot(tm, vm, "o", ms=3, label=f"measured PWM {pwm}")
            ax.plot(tm, pm, lw=1.2, color=line.get_color(), label=f"frozen delay+slew, PWM {pwm}")
            axr.plot(tm, vm - pm, lw=1, color=line.get_color())
        ax.set_title(f"{wheel} wheel (mean of COMPLETE trials; reverse shown mirrored)")
        ax.set_ylabel("|wheel speed| (counts/s)")
        axr.axhline(0, color="0.3", lw=0.8)
        axr.set_ylabel("residual (counts/s)")
        axr.set_xlabel("time since stop row (ms)")
        for a in (ax, axr):
            a.grid(alpha=0.3)
    axes[0, 1].legend(fontsize=8)
    fig.tight_layout()
    save(fig, args.out / "08_extrapolation_fits.png")
    print(f"\nWrote results to {args.out.resolve()}")


if __name__ == "__main__":
    main()
