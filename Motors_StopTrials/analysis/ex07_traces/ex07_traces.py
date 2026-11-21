"""Motor Exercise 07 on J's raw per-sample stop traces.
Speed and phases exactly as the ex07 notebook (count_change / interval, omega_0 and
omega_inf = median of initial_hold / final_hold). Candidates: the notebook's three
(instantaneous, slew S, first-order lag tau) plus two delayed variants (dead time d).
Model speed is averaged over each sample interval (same as the measurement).
Parameters: least squares on post-stop speed (0..450 ms), pooled over split=='fit'
(airborne PWM 80 + 160, both wheels), then frozen for every held-back trial."""
import sys, numpy as np, pandas as pd
from scipy.optimize import least_squares
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
CSV, OUT = sys.argv[1], sys.argv[2]
d = pd.read_csv(CSV).sort_values(["trial_id", "sample_num"])
d["t"] = (d.timestamp_ms - d.step_timestamp_ms) / 1000
g = d.groupby("trial_id")
d["dt"] = g.timestamp_ms.diff() / 1000
d["speed_cps"] = g.encoder_count.diff() / d.dt
d = d.dropna(subset=["speed_cps"])
lvl = d.groupby("trial_id").apply(lambda x: pd.Series(dict(
    w0=x.loc[x.phase == "initial_hold", "speed_cps"].median(),
    winf=x.loc[x.phase == "final_hold", "speed_cps"].median())), include_groups=False)
d = d.join(lvl, on="trial_id")

MODELS = {"instantaneous": [], "slew": ["S"], "first-order lag": ["tau"],
          "delay + slew": ["d", "S"], "delay + lag": ["d", "tau"]}
def pos(m, t, w0, winf, p):
    """Integral of predicted speed from 0 to t (t>=0), relative to winf drift."""
    t = np.maximum(t, 0); D = w0 - winf
    if m == "instantaneous": dd, core = 0, lambda u: 0 * u
    elif m in ("slew", "delay + slew"):
        dd, S = (0, p[0]) if m == "slew" else p
        T = abs(D) / S
        core = lambda u: D * (np.minimum(u, T) - np.minimum(u, T) ** 2 / (2 * T))
    else:
        dd, tau = (0, p[0]) if m == "first-order lag" else p
        core = lambda u: D * tau * (1 - np.exp(-u / tau))
    return winf * t + D * np.minimum(t, dd) + core(np.maximum(t - dd, 0))
def predict(m, x, p):
    t1, t0 = x.t.values, x.t.values - x.dt.values
    pre = np.where(t1 <= 0, x.w0.values, np.nan)
    a = pos(m, t1, x.w0.values, x.winf.values, p); b = pos(m, t0, x.w0.values, x.winf.values, p)
    # part of the interval before t=0 runs at w0
    before = np.clip(np.minimum(t1, 0) - t0, 0, None) * x.w0.values
    v = (a - b + before) / x.dt.values
    return np.where(t1 <= 0, x.w0.values, v)

post = lambda x: x[(x.t > 0) & (x.t <= 0.45)]
fit = post(d[d.split == "fit"])
x0 = {"S": 5000, "tau": 0.15, "d": 0.05}
bounds = {"S": (100, 1e5), "tau": (0.005, 2), "d": (0, 0.2)}
params = {}
for m, names in MODELS.items():
    if not names: params[m] = []; continue
    r = least_squares(lambda p: predict(m, fit, p) - fit.speed_cps.values,
                      [x0[n] for n in names], bounds=([bounds[n][0] for n in names], [bounds[n][1] for n in names]),
                      x_scale=[x0[n] for n in names])
    params[m] = list(r.x)
for m in MODELS: d[m] = predict(m, d, params[m])

# coast counts: measured vs predicted (total after stop, t -> inf, ignoring winf)
def coast_pred(m, w0, p):
    if m == "instantaneous": return 0 * w0
    if m == "slew": return w0 ** 2 / (2 * p[0])
    if m == "first-order lag": return w0 * p[0]
    if m == "delay + slew": return w0 * p[0] + w0 ** 2 / (2 * p[1])
    return w0 * p[0] + w0 * p[1]
rows = []
for tid, x in d.groupby("trial_id"):
    stop_cnt = x.loc[x.t <= 0, "encoder_count"].iloc[-1]
    coast = abs(x.encoder_count.iloc[-1] - stop_cnt)
    px = post(x)
    for m in MODELS:
        rows.append(dict(trial_id=tid, split=x.split.iloc[0], condition=x.condition.iloc[0],
            drive_pwm=x.drive_pwm.iloc[0], wheel=x.wheel.iloc[0], model=m, w0=x.w0.iloc[0],
            mae_post_cps=np.mean(np.abs(px.speed_cps - px[m])),
            mae_notebook_cps=np.mean(np.abs(x.speed_cps - x[m])),
            coast_meas=coast, coast_pred=coast_pred(m, abs(x.w0.iloc[0]), params[m])))
E = pd.DataFrame(rows); E["coast_err_pct"] = 100 * (E.coast_pred - E.coast_meas) / E.coast_meas
E.to_csv(f"{OUT}/ex07_trace_errors_per_trial.csv", index=False)
E["set"] = np.where(E.split == "fit", "air fit (80,160)",
           np.where(E.condition == "air", "air held back", "floor held back"))
S = E.groupby(["set", "model"]).agg(n=("trial_id", "nunique"), mae_post_cps=("mae_post_cps", "mean"),
    mae_notebook_cps=("mae_notebook_cps", "mean"), coast_err_pct_mean=("coast_err_pct", "mean"),
    coast_abs_err_pct=("coast_err_pct", lambda s: s.abs().mean())).round(1)
S.to_csv(f"{OUT}/ex07_trace_error_summary.csv")
S2 = E.groupby(["condition", "drive_pwm", "model"]).agg(n=("trial_id", "nunique"), mae_post_cps=("mae_post_cps", "mean"),
    coast_meas=("coast_meas", "mean"), coast_pred=("coast_pred", "mean"), coast_err_pct=("coast_err_pct", "mean")).round(1)
S2.to_csv(f"{OUT}/ex07_trace_error_by_pwm.csv")
P = pd.DataFrame([dict(model=m, **dict(zip(MODELS[m], params[m]))) for m in MODELS])
P.to_csv(f"{OUT}/ex07_frozen_parameters.csv", index=False)
print(P.round(4).to_string(index=False)); print(S.to_string()); print(S2.to_string())

# ---------- figure
COL = {"instantaneous": "#8a8a8a", "slew": "#2a78d6", "first-order lag": "#1baf7a",
       "delay + slew": "#eb6834", "delay + lag": "#9b59b6"}
SHOW = ["instantaneous", "slew", "first-order lag", "delay + slew"]
fig, ax = plt.subplots(1, 3, figsize=(11, 3.3), gridspec_kw=dict(width_ratios=[1, 1, 1.05]))
def trace_panel(a, cond, pwm, title):
    x = d[(d.condition == cond) & (d.drive_pwm == pwm) & (d.wheel == "left")].copy()
    x["tb"] = (x.t * 100).round() / 100
    for tid, xx in x.groupby("trial_id"):
        a.plot(xx.t * 1000, xx.speed_cps, ".", color="k", ms=2, alpha=.35)
    for m in SHOW:
        mm = x.groupby("tb")[m].mean()
        a.plot(mm.index * 1000, mm.values, color=COL[m], lw=1.6, label=m)
    a.axvline(0, color="k", ls="--", lw=.8); a.set_xlim(-100, 450)
    a.set_title(title, fontsize=9); a.set_xlabel("time from PWM→0 (ms)"); a.set_ylabel("left wheel speed (counts/s)")
trace_panel(ax[0], "air", 120, "(a) wheels off ground, PWM 120 (held back)")
trace_panel(ax[1], "floor", 120, "(b) on floor, PWM 120 (held back)")
ax[0].legend(fontsize=7, frameon=False)
sets = ["air fit (80,160)", "air held back", "floor held back"]
w = 0.16
for i, m in enumerate(list(MODELS)):
    vals = [S.loc[(s, m), "mae_post_cps"] for s in sets]
    ax[2].bar(np.arange(3) + (i - 2) * w, vals, w, color=COL[m], label=m)
ax[2].set_xticks(range(3)); ax[2].set_xticklabels(["air fit\n(80,160)", "air held back\n(60,120,200,−120)", "floor held back\n(80,120,160)"], fontsize=8)
ax[2].set_ylabel("mean |error| after stop (counts/s)"); ax[2].set_title("(c) error, parameters frozen from air fit", fontsize=9)
ax[2].set_ylim(0, 820); ax[2].legend(fontsize=7, frameon=False, ncol=2, loc="upper right")
fig.tight_layout(); fig.savefig(f"{OUT}/fig_ex07_traces.png", dpi=200); fig.savefig(f"{OUT}/fig_ex07_traces.pdf")

# floor-only refit of delay + slew (NOT used for the held-back test; tells how far the floor differs)
fl = post(d[d.condition == "floor"])
r = least_squares(lambda p: predict("delay + slew", fl, p) - fl.speed_cps.values, [0.05, 5000],
                  bounds=([0, 100], [0.2, 1e5]), x_scale=[0.05, 5000])
print("floor-only delay+slew refit: d=%.4f s, S=%.0f cps2" % tuple(r.x))
pd.DataFrame([dict(model="delay + slew (floor-only refit, diagnostic)", d=r.x[0], S=r.x[1])]).to_csv(f"{OUT}/ex07_floor_refit.csv", index=False)
