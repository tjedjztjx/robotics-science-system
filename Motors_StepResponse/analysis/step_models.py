"""Compare candidate models of the wheel-speed step response (motors Exercise 07 style).

Usage:
    python step_models.py ../measurements/20261022_step_080_160 ../measurements/20261022_step_160_080 \
        --fit 80-160 --test 160-80 --out step_analysis_output

Each COMPLETE trial is aligned at its #STEP_EVENT (t = 0 at t_step, the time the U1 request
was sent). For each wheel separately:

    omega0    speed over the last HOLD_WINDOW_MS of INITIAL_HOLD (counts/s, per trial).
    omega_inf speed over the last HOLD_WINDOW_MS of FINAL_HOLD (counts/s, per trial).
    measured  speed over each recorded interval from raw counts and the measured interval:
              (n_k - n_{k-1}) / (t_k - t_{k-1}). No smoothing. Every interval that overlaps
              0..FIT_WINDOW_MS after t_step is used.
    models    (all use the trial's own omega0 and omega_inf; D = omega_inf - omega0)
      1 instantaneous       v = omega_inf for t > 0
      2 slew                v ramps from omega0 at rate S until it reaches omega_inf
      3 first-order         v = omega0 + D (1 - exp(-t / tau))
      4 delay + slew        model 2 started at t = d
      5 delay + first-order model 3 started at t = d
      6 slew + first-order  dv/dt = clip((omega_inf - v) / tau, -S, S): a first-order lag
                            whose rate of change is limited to S (ramp first, then the
                            exponential tail once the remaining gap is below S tau)
    Each model is compared interval by interval: the predicted interval speed is the mean of
    the model speed over the same interval as the measurement, so the 10 ms sampling does
    not favour any model.

Parameters are fitted by least squares on speed residuals over FIT_WINDOW_MS after the
step, pooled over the fit-transition trials, then frozen and used to predict the held-out
transition. The venv has no scipy, so fitting is a coarse-to-fine grid search (1-2
parameters).

Outputs (in --out; existing files are never overwritten):
    step_model_fits.csv         parameters, RMS residual on fit / held-out set, and mean
                                residual in early / middle / late windows (systematic error)
    06_step_model_fits.png      mean measured trace with each model's prediction, fit
                                transition on the left, held-out on the right, mean
                                residual underneath
    07_step_residuals.png       residuals of every trial vs time, per model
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
FIT_WINDOW_MS = 500
SIM_DT = 0.0005                              # model integration step (s)
RESID_WINDOWS_MS = [(0, 100), (100, 250), (250, 500)]
WHEELS = {"left": "left_encoder_count", "right": "right_encoder_count"}
MODELS = ["instantaneous", "slew", "first-order", "delay+slew", "delay+first-order",
          "slew+first-order"]
COLOURS = dict(zip(MODELS, ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#8b5cf6",
                            "#d6336c"]))


# ---------------------------------------------------------------- models
def speed(model, t, w0, wi, p):
    """Model speed (counts/s) at times t (s, t >= 0) after the step."""
    t = np.asarray(t, dtype=float)
    D = wi - w0
    if model == "instantaneous":
        return np.full_like(t, wi)
    if model in ("slew", "delay+slew"):
        d, S = (0.0, p[0]) if model == "slew" else p
        u = np.clip(t - d, 0.0, None)
        return w0 + np.sign(D) * np.minimum(S * u, abs(D))
    if model in ("first-order", "delay+first-order"):
        d, tau = (0.0, p[0]) if model == "first-order" else p
        u = np.clip(t - d, 0.0, None)
        return w0 + D * (1 - np.exp(-u / tau))
    if model == "slew+first-order":
        S, tau = p
        t1 = max(abs(D) - S * tau, 0.0) / S   # end of the rate-limited ramp
        gap1 = min(abs(D), S * tau)            # remaining gap when the ramp ends
        ramp = w0 + np.sign(D) * S * t
        tail = wi - np.sign(D) * gap1 * np.exp(-(t - t1) / tau)
        return np.where(t < t1, ramp, tail)
    raise ValueError(model)


GRID_T = np.arange(0.0, FIT_WINDOW_MS / 1000 + 0.05, SIM_DT)


def counts_since_step(model, t, w0, wi, p):
    """Predicted counts travelled since t = 0 at times t (s); omega0 before the step."""
    v = speed(model, GRID_T, w0, wi, p)
    x = np.concatenate([[0.0], np.cumsum((v[1:] + v[:-1]) / 2 * SIM_DT)])
    t = np.asarray(t, dtype=float)
    return np.where(t <= 0, w0 * t, np.interp(np.clip(t, 0, None), GRID_T, x))


# grid ranges (seconds, counts/s^2); refined around the best point
GRIDS = {
    "instantaneous": [],
    "slew": [(500.0, 60000.0)],
    "first-order": [(0.005, 0.4)],
    "delay+slew": [(0.0, 0.15), (500.0, 60000.0)],
    "delay+first-order": [(0.0, 0.15), (0.005, 0.4)],
    "slew+first-order": [(500.0, 60000.0), (0.005, 0.4)],
}


# ---------------------------------------------------------------- data
def read_events(folder):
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
        m = re.match(r"#TRIAL_END,(\d+),(\w+)", line)
        if m:
            trials.setdefault(int(m.group(1)), {})["status"] = m.group(2)
    return trials


def hold_speed(g, phase, col):
    rows = g[g["phase"] == phase]
    w = rows[rows["timestamp_ms"] >= rows["timestamp_ms"].iloc[-1] - HOLD_WINDOW_MS]
    t0, t1 = w["timestamp_ms"].iloc[0], w["timestamp_ms"].iloc[-1]
    return (w[col].iloc[-1] - w[col].iloc[0]) / ((t1 - t0) / 1000)


def load_traces(folders):
    """Return a list of per-trial, per-wheel traces aligned at t_step."""
    traces = []
    for folder in folders:
        df = pd.read_csv(folder / CSV_NAME)
        events = read_events(folder)
        for trial, g in df.groupby("trial_num"):
            info = events.get(trial, {})
            if info.get("status") != "COMPLETE" or "t_step" not in info:
                continue
            g = g.sort_values("sample_num").reset_index(drop=True)
            t = (g["timestamp_ms"].to_numpy() - info["t_step"]) / 1000.0
            k = np.arange(1, len(g))
            k = k[(t[k] > t[k - 1]) & (t[k] > 0) & (t[k - 1] < FIT_WINDOW_MS / 1000)]
            for wheel, col in WHEELS.items():
                n = g[col].to_numpy(dtype=float)
                traces.append(dict(
                    folder=folder.name, trial=trial, wheel=wheel,
                    transition=f"{info['u0']}-{info['u1']}",
                    w0=hold_speed(g, "INITIAL_HOLD", col), wi=hold_speed(g, "FINAL_HOLD", col),
                    t_a=t[k - 1], t_b=t[k], v=(n[k] - n[k - 1]) / (t[k] - t[k - 1])))
    return traces


def predicted_speeds(model, tr, p):
    xa = counts_since_step(model, tr["t_a"], tr["w0"], tr["wi"], p)
    xb = counts_since_step(model, tr["t_b"], tr["w0"], tr["wi"], p)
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
        axes = [np.linspace(lo, hi, 31) for lo, hi in bounds]
        for p in np.array(np.meshgrid(*axes)).reshape(len(axes), -1).T:
            e = rms(residuals(model, traces, tuple(p)))
            if best is None or e < best[0]:
                best = (e, tuple(p))
        bounds = [[max(lo0, c - (hi - lo) / 8), min(hi0, c + (hi - lo) / 8)]
                  for c, (lo, hi), (lo0, hi0) in zip(best[1], bounds, grid)]
    return best[1]


def describe(model, p):
    names = {"slew": ["S_cps2"], "first-order": ["tau_ms"], "delay+slew": ["d_ms", "S_cps2"],
             "delay+first-order": ["d_ms", "tau_ms"], "slew+first-order": ["S_cps2", "tau_ms"]}
    return {k: v * (1000 if k.endswith("_ms") else 1)
            for k, v in zip(names.get(model, []), p)}


def window_means(model, traces, p):
    """Mean residual (counts/s) in each RESID_WINDOWS_MS window, pooled over trials."""
    tm = np.concatenate([(tr["t_a"] + tr["t_b"]) / 2 * 1000 for tr in traces])
    r = residuals(model, traces, p)
    return {f"mean_resid_{a}_{b}ms": float(np.mean(r[(tm >= a) & (tm < b)]))
            for a, b in RESID_WINDOWS_MS}


# ---------------------------------------------------------------- plots
def mean_trace(traces, values=None):
    """Mean over trials at each interval index (intervals are ~10 ms, aligned at t_step)."""
    k = min(len(tr["v"]) for tr in traces)
    tm = np.mean([(tr["t_a"][:k] + tr["t_b"][:k]) / 2 for tr in traces], axis=0) * 1000
    vals = values if values is not None else [tr["v"] for tr in traces]
    return tm, np.mean([v[:k] for v in vals], axis=0)


def save(fig, path):
    if path.exists():
        print(f"not overwriting existing {path}")
        return
    fig.savefig(path, dpi=150)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument("--fit", default="80-160", help="transition used for fitting, U0-U1")
    parser.add_argument("--test", default="160-80", help="held-out transition, U0-U1")
    parser.add_argument("--out", type=Path, default=Path("step_analysis_output"))
    args = parser.parse_args()
    traces = load_traces(args.folders)
    args.out.mkdir(parents=True, exist_ok=True)

    rows, params, sets = [], {}, {}
    for wheel in WHEELS:
        tw = [tr for tr in traces if tr["wheel"] == wheel]
        sets[wheel] = ([tr for tr in tw if tr["transition"] == args.fit],
                       [tr for tr in tw if tr["transition"] == args.test])
        fit_set, test_set = sets[wheel]
        for model in MODELS:
            p = fit(model, fit_set)
            params[wheel, model] = p
            row = dict(wheel=wheel, model=model, n_fit_trials=len(fit_set),
                       n_test_trials=len(test_set), **describe(model, p),
                       rms_fit_cps=rms(residuals(model, fit_set, p)),
                       rms_test_cps=rms(residuals(model, test_set, p)))
            row.update({f"fit_{k}": v for k, v in window_means(model, fit_set, p).items()})
            row.update({f"test_{k}": v for k, v in window_means(model, test_set, p).items()})
            rows.append(row)

    table = pd.DataFrame(rows)
    csv_path = args.out / "step_model_fits.csv"
    if csv_path.exists():
        print(f"not overwriting existing {csv_path}")
    else:
        table.to_csv(csv_path, index=False, float_format="%.1f")
    with pd.option_context("display.width", 300, "display.max_columns", None,
                           "display.float_format", "{:.1f}".format):
        print(f"Fit on {args.fit}, held out {args.test}, "
              f"window 0-{FIT_WINDOW_MS} ms after t_step\n")
        print(table.to_string(index=False))

    # fits: per wheel, fit transition (left) and held-out (right), mean residual underneath
    fig, axes = plt.subplots(4, 2, figsize=(12, 11), sharex=True,
                             gridspec_kw=dict(height_ratios=[3, 1.3, 3, 1.3]))
    for i, wheel in enumerate(WHEELS):
        for j, (label, sub) in enumerate(zip(["fit", "held out"], sets[wheel])):
            ax, axr = axes[2 * i, j], axes[2 * i + 1, j]
            tm, vm = mean_trace(sub)
            ax.plot(tm, vm, "o", ms=3, color="0.25", label="measured (mean of trials)")
            for model in MODELS:
                _, pm = mean_trace(sub, [predicted_speeds(model, tr, params[wheel, model])
                                         for tr in sub])
                ax.plot(tm, pm, lw=1.2, color=COLOURS[model], label=model)
                axr.plot(tm, vm - pm, lw=1, color=COLOURS[model])
            tr0 = sub[0]["transition"].replace("-", " -> ")
            ax.set_title(f"{wheel} wheel, PWM {tr0} ({label}, {len(sub)} trials)")
            ax.set_ylabel("wheel speed (counts/s)")
            axr.axhline(0, color="0.3", lw=0.8)
            axr.set_ylabel("residual (counts/s)")
            for a in (ax, axr):
                a.grid(alpha=0.3)
    for ax in axes[-1]:
        ax.set_xlabel("time since step request (ms)")
    axes[0, 1].legend(fontsize=8)
    fig.tight_layout()
    save(fig, args.out / "06_step_model_fits.png")

    # residuals of every trial, one row per model
    fig, axes = plt.subplots(len(MODELS), 4, figsize=(16, 2.2 * len(MODELS)),
                             sharex=True, sharey=True)
    for i, model in enumerate(MODELS):
        for j, (wheel, label) in enumerate([(w, l) for w in WHEELS for l in ("fit", "held out")]):
            ax = axes[i, j]
            sub = sets[wheel][0 if label == "fit" else 1]
            for tr in sub:
                tm = (tr["t_a"] + tr["t_b"]) / 2 * 1000
                ax.plot(tm, tr["v"] - predicted_speeds(model, tr, params[wheel, model]),
                        lw=0.7, color=COLOURS[model], alpha=0.7)
            ax.axhline(0, color="0.3", lw=0.8)
            ax.grid(alpha=0.3)
            if i == 0:
                ax.set_title(f"{wheel}, {label}")
            if j == 0:
                ax.set_ylabel(f"{model}\nresidual (counts/s)", fontsize=8)
            if i == len(MODELS) - 1:
                ax.set_xlabel("time since step request (ms)")
    fig.tight_layout()
    save(fig, args.out / "07_step_residuals.png")
    print(f"\nWrote results to {args.out.resolve()}")


if __name__ == "__main__":
    main()
