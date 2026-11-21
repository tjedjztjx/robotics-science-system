"""Compare candidate models of the post-stop wheel speed (motors Exercise 07 style).

Usage:
    python stop_models.py ../measurements/20261021_pwm080 ../measurements/20261021_pwm120 \
        ../measurements/20261021_pwm160 --fit-pwm 80 160 --test-pwm 120 --out stop_analysis_output

Each COMPLETE trial is aligned at its stop row (first snapshot with zero requested PWM
after the drive phase; t = 0 at that row's timestamp). For each wheel separately:

    v0        speed over the PRE_WINDOW_MS before the stop row (counts/s, per trial).
    measured  speed over each recorded interval after the stop, from raw counts and the
              measured interval: (n_k - n_{k-1}) / (t_k - t_{k-1}). No smoothing.
    models    (all use the trial's own v0; x(t) is the predicted counts since t = 0)
      1 instantaneous      v = 0 for t > 0
      2 delay + slew       v = v0 until d, then v0 - S (t - d), floored at 0
      3 first-order        v = v0 exp(-t / tau)
      4 delay + first-order v = v0 until d, then v0 exp(-(t - d) / tau)
    Each model is compared interval by interval: the predicted interval speed is
    (x(t_k) - x(t_{k-1})) / (t_k - t_{k-1}), i.e. averaged over the same interval as the
    measurement, so the 10 ms sampling does not favour any model.

Parameters are fitted by least squares on speed residuals over FIT_WINDOW_MS after the
stop, pooled over the fit-PWM trials, then frozen and used to predict the held-out PWM.
The venv has no scipy, so fitting is a coarse-to-fine grid search (1-2 parameters).

Outputs (in --out):
    stop_model_fits.csv     parameters, RMS residual on fit / held-out set, predicted vs
                            measured counts after stop at the held-out PWM
    stop_model_slew_by_pwm.csv  model 2 fitted separately per PWM (does S depend on speed?)
    03_model_fits.png       mean measured trace per PWM with each model's prediction
    04_residuals.png        held-out residuals vs time, per model
"""

import argparse
import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

CSV_NAME = "motor_exercise02_encoder_snapshots.csv"
PRE_WINDOW_MS = 500
FIT_WINDOW_MS = 500
WHEELS = {"left": "left_encoder_count", "right": "right_encoder_count"}
MODELS = ["instantaneous", "delay+slew", "first-order", "delay+first-order"]
COLOURS = dict(zip(MODELS, ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]))


# ---------------------------------------------------------------- models
def counts_since_stop(model, t, v0, p):
    """Predicted counts travelled between t = 0 and t (seconds) for one trial."""
    t = np.asarray(t, dtype=float)
    if model == "instantaneous":
        return np.zeros_like(t)
    if model == "delay+slew":
        d, S = p
        t_end = v0 / S                       # ramp duration
        u = np.clip(t - d, 0.0, t_end)       # time spent on the ramp so far
        return v0 * np.minimum(t, d) + v0 * u - 0.5 * S * u ** 2
    if model == "first-order":
        (tau,) = p
        return v0 * tau * (1 - np.exp(-t / tau))
    if model == "delay+first-order":
        d, tau = p
        u = np.clip(t - d, 0.0, None)
        return v0 * np.minimum(t, d) + v0 * tau * (1 - np.exp(-u / tau))
    raise ValueError(model)


def total_counts(model, v0, p):
    """Predicted counts after the stop as t -> infinity."""
    if model == "instantaneous":
        return 0.0
    if model == "delay+slew":
        d, S = p
        return v0 * d + v0 ** 2 / (2 * S)
    if model == "first-order":
        return v0 * p[0]
    return v0 * (p[0] + p[1])


# grid ranges (seconds, counts/s^2); refined around the best point
GRIDS = {
    "instantaneous": [],
    "delay+slew": [(0.0, 0.15), (1000.0, 30000.0)],
    "first-order": [(0.005, 0.4)],
    "delay+first-order": [(0.0, 0.15), (0.005, 0.4)],
}


# ---------------------------------------------------------------- data
def read_status(folder):
    status = {}
    log = folder / "events.log"
    if log.exists():
        for line in log.read_text(errors="replace").splitlines():
            m = re.match(r"#TRIAL_END,(\d+),(\w+)", line.strip())
            if m:
                status[int(m.group(1))] = m.group(2)
    return status


def load_traces(folders):
    """Return a list of per-trial, per-wheel traces aligned at the stop row."""
    traces = []
    for folder in folders:
        df = pd.read_csv(folder / CSV_NAME)
        status = read_status(folder)
        for trial, g in df.groupby("trial_num"):
            if status.get(trial) != "COMPLETE":
                continue
            g = g.sort_values("sample_num").reset_index(drop=True)
            moving = (g["requested_left_pwm"] != 0) | (g["requested_right_pwm"] != 0)
            s = moving[moving].index.max() + 1
            pwm = int(g.loc[s - 1, "requested_left_pwm"])
            t = (g["timestamp_ms"] - g.loc[s, "timestamp_ms"]).to_numpy() / 1000.0
            for wheel, col in WHEELS.items():
                n = g[col].to_numpy(dtype=float)
                pre = (t <= 0) & (t >= -PRE_WINDOW_MS / 1000)
                i0, i1 = np.flatnonzero(pre)[[0, -1]]
                v0 = (n[i1] - n[i0]) / (t[i1] - t[i0])
                post = np.arange(s + 1, len(g))
                post = post[t[post] <= FIT_WINDOW_MS / 1000 + 1e-9]
                traces.append(dict(
                    folder=folder.name, trial=trial, pwm=pwm, wheel=wheel, v0=v0,
                    t_a=t[post - 1], t_b=t[post],
                    v=(n[post] - n[post - 1]) / (t[post] - t[post - 1]),
                    coast=n[-1] - n[s]))
    return traces


def predicted_speeds(model, tr, p):
    xa = counts_since_stop(model, tr["t_a"], tr["v0"], p)
    xb = counts_since_stop(model, tr["t_b"], tr["v0"], p)
    return (xb - xa) / (tr["t_b"] - tr["t_a"])


def residuals(model, traces, p):
    return np.concatenate([tr["v"] - predicted_speeds(model, tr, p) for tr in traces])


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def fit(model, traces):
    grid = GRIDS[model]
    if not grid:
        return ()
    bounds = [list(b) for b in grid]
    best = None
    for _ in range(6):                       # coarse-to-fine
        axes = [np.linspace(lo, hi, 41) for lo, hi in bounds]
        for p in np.array(np.meshgrid(*axes)).reshape(len(axes), -1).T:
            e = rms(residuals(model, traces, tuple(p)))
            if best is None or e < best[0]:
                best = (e, tuple(p))
        bounds = [[max(lo0, c - (hi - lo) / 8), min(hi0, c + (hi - lo) / 8)]
                  for c, (lo, hi), (lo0, hi0) in zip(best[1], bounds, grid)]
    return best[1]


def describe(model, p):
    if model == "delay+slew":
        return dict(d_ms=p[0] * 1000, S_cps2=p[1])
    if model == "first-order":
        return dict(tau_ms=p[0] * 1000)
    if model == "delay+first-order":
        return dict(d_ms=p[0] * 1000, tau_ms=p[1] * 1000)
    return {}


# ---------------------------------------------------------------- plots
def mean_trace(traces, values=None):
    """Mean over trials at each interval index (intervals are ~10 ms, aligned at the stop)."""
    k = min(len(tr["v"]) for tr in traces)
    tm = np.mean([(tr["t_a"][:k] + tr["t_b"][:k]) / 2 for tr in traces], axis=0) * 1000
    vals = values if values is not None else [tr["v"] for tr in traces]
    return tm, np.mean([v[:k] for v in vals], axis=0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument("--fit-pwm", nargs="+", type=int, default=[80, 160])
    parser.add_argument("--test-pwm", nargs="+", type=int, default=[120])
    parser.add_argument("--out", type=Path, default=Path("stop_analysis_output"))
    args = parser.parse_args()
    traces = load_traces(args.folders)
    args.out.mkdir(parents=True, exist_ok=True)

    rows, slew_rows, params = [], [], {}
    for wheel in WHEELS:
        tw = [tr for tr in traces if tr["wheel"] == wheel]
        fit_set = [tr for tr in tw if tr["pwm"] in args.fit_pwm]
        test_set = [tr for tr in tw if tr["pwm"] in args.test_pwm]
        for model in MODELS:
            p = fit(model, fit_set)
            params[wheel, model] = p
            row = dict(wheel=wheel, model=model, n_fit_trials=len(fit_set),
                       n_test_trials=len(test_set), **describe(model, p),
                       rms_fit_cps=rms(residuals(model, fit_set, p)),
                       rms_test_cps=rms(residuals(model, test_set, p)),
                       test_coast_measured=np.mean([tr["coast"] for tr in test_set]),
                       test_coast_predicted=np.mean([total_counts(model, tr["v0"], p)
                                                     for tr in test_set]))
            rows.append(row)
        for pwm in sorted({tr["pwm"] for tr in tw}):
            sub = [tr for tr in tw if tr["pwm"] == pwm]
            p = fit("delay+slew", sub)
            slew_rows.append(dict(wheel=wheel, pwm=pwm, n_trials=len(sub),
                                  v0_mean_cps=np.mean([tr["v0"] for tr in sub]),
                                  d_ms=p[0] * 1000, S_cps2=p[1],
                                  rms_cps=rms(residuals("delay+slew", sub, p))))

    table = pd.DataFrame(rows)
    table.to_csv(args.out / "stop_model_fits.csv", index=False, float_format="%.1f")
    slew = pd.DataFrame(slew_rows)
    slew.to_csv(args.out / "stop_model_slew_by_pwm.csv", index=False, float_format="%.1f")
    with pd.option_context("display.width", 250, "display.max_columns", None,
                           "display.float_format", "{:.1f}".format):
        print(f"Fit on PWM {args.fit_pwm}, held out PWM {args.test_pwm}, "
              f"window 0-{FIT_WINDOW_MS} ms after stop\n")
        print(table.to_string(index=False))
        print("\nDelay + slew fitted separately per PWM (diagnostic only):\n")
        print(slew.to_string(index=False))

    pwms = sorted({tr["pwm"] for tr in traces})
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), sharey=True)
    for ax, wheel in zip(axes, WHEELS):
        for pwm in pwms:
            sub = [tr for tr in traces if tr["wheel"] == wheel and tr["pwm"] == pwm]
            tm, vm = mean_trace(sub)
            held = pwm in args.test_pwm
            ax.plot(tm, vm, "o", ms=3, color="0.25" if not held else "0.55",
                    label=f"measured PWM {pwm}" + (" (held out)" if held else ""))
            for model in MODELS:
                _, pm = mean_trace(sub, [predicted_speeds(model, tr, params[wheel, model])
                                         for tr in sub])
                ax.plot(tm, pm, lw=1, color=COLOURS[model], ls="--" if held else "-",
                        label=model if pwm == pwms[0] else None)
        ax.set_title(f"{wheel} wheel (mean of COMPLETE trials per PWM)")
        ax.set_xlabel("time since stop row (ms)")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("wheel speed (counts/s)")
    axes[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(args.out / "03_model_fits.png", dpi=150)

    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), sharey=True)
    for ax, wheel in zip(axes, WHEELS):
        sub = [tr for tr in traces if tr["wheel"] == wheel and tr["pwm"] in args.test_pwm]
        for model in MODELS:
            first = True
            for tr in sub:
                tm = (tr["t_a"] + tr["t_b"]) / 2 * 1000
                ax.plot(tm, tr["v"] - predicted_speeds(model, tr, params[wheel, model]),
                        lw=0.8, color=COLOURS[model], alpha=0.8, label=model if first else None)
                first = False
        ax.axhline(0, color="0.3", lw=0.8)
        ax.set_title(f"{wheel} wheel, held-out PWM {args.test_pwm} (each trial)")
        ax.set_xlabel("time since stop row (ms)")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("residual, measured - predicted (counts/s)")
    axes[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(args.out / "04_residuals.png", dpi=150)
    print(f"\nWrote results to {args.out.resolve()}")


if __name__ == "__main__":
    main()
