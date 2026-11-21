"""Fit a delay + constant-deceleration stop model to floor line-stop trials.

Fit set: PWM 80 and 160. PWM 120 is only predicted, never used in the fit.
Per wheel, position after the zero-PWM row, with v0 = that trial's pre-stop speed:
    c(t) = v0*t                                     for t <= d
    c(t) = v0*d + v0*(t-d) - S*(t-d)^2/2            for d < t <= d + v0/S
    c(t) = v0*d + v0^2/(2*S)                        afterwards

Usage: python floor_fit.py FIT_DIR [FIT_DIR ...] --test TEST_DIR --out OUT_DIR
"""
import argparse
import math
from pathlib import Path

import numpy as np
import pandas as pd

MM = 2 * math.pi * 16.0 / 358.3
PRE_MS = 200
WHEELS = {"L": "left_encoder_count", "R": "right_encoder_count"}


def trials(folder):
    df = pd.read_csv(Path(folder) / "linestop_snapshots.csv")
    out = []
    for n, g in df.groupby("trial_num"):
        g = g.sort_values("sample_num")
        st = g[g.state == "STOPPING"]
        dr = g[g.state == "DRIVING"]
        if st.empty or dr.empty:
            continue
        t0 = st.timestamp_ms.iloc[0]
        pre = g[(g.timestamp_ms <= t0) & (g.timestamp_ms >= t0 - PRE_MS) & (g.state != "BASELINE")]
        item = {"folder": Path(folder).name, "trial": n, "pwm": int(dr.requested_left_pwm.iloc[0])}
        for w, c in WHEELS.items():
            dt = (pre.timestamp_ms.iloc[-1] - pre.timestamp_ms.iloc[0]) / 1000
            item[w] = {"v0": (pre[c].iloc[-1] - pre[c].iloc[0]) / dt,
                       "t": (st.timestamp_ms.values - t0) / 1000,
                       "c": (st[c].values - st[c].iloc[0]).astype(float)}
        out.append(item)
    return out


def model(t, v0, d, s):
    tau = np.clip(t - d, 0, v0 / s)
    return v0 * np.minimum(t, d) + v0 * tau - s * tau ** 2 / 2


def fit(items, w):
    """Coarse grid then two refinements; no SciPy in this venv."""
    def sse(d, s):
        return sum(((model(i[w]["t"], i[w]["v0"], d, s) - i[w]["c"]) ** 2).sum() for i in items)
    n = sum(len(i[w]["t"]) for i in items)
    dc, sc, dw, sw = 0.1, 8000.0, 0.1, 7500.0
    for _ in range(4):
        grid = [(sse(d, s), d, s) for d in np.linspace(max(dc - dw, 0), dc + dw, 21)
                for s in np.linspace(max(sc - sw, 500), sc + sw, 21)]
        e, dc, sc = min(grid)
        dw, sw = dw / 5, sw / 5
    return dc, sc, math.sqrt(e / n)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("fit", nargs="+")
    ap.add_argument("--test", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    fit_items = [i for f in a.fit for i in trials(f)]
    test_items = trials(a.test)
    rows, params = [], {}
    air = {"L": (0.056, 6770.3), "R": (0.053, 8378.1)}
    for w in WHEELS:
        d, s, rms = fit(fit_items, w)
        params[w] = (d, s)
        print(f"{w}: d={d*1000:.1f} ms S={s:.0f} counts/s^2 fit RMS={rms:.1f} counts ({rms*MM:.2f} mm)")
        for name, (dd, ss) in {"floor_fit": (d, s), "airborne": air[w]}.items():
            for label, items in {"fit": fit_items, "test": test_items}.items():
                for pwm in sorted({i["pwm"] for i in items}):
                    sub = [i for i in items if i["pwm"] == pwm]
                    pred = np.array([i[w]["v0"] * dd + i[w]["v0"] ** 2 / (2 * ss) for i in sub]) * MM
                    obs = np.array([i[w]["c"][-1] for i in sub]) * MM
                    rows.append(dict(wheel=w, params=name, set=label, pwm=pwm, n=len(sub),
                                     v0=round(np.mean([i[w]["v0"] for i in sub]), 1),
                                     obs_coast_mm=round(obs.mean(), 2), obs_sd=round(obs.std(ddof=1), 2),
                                     pred_coast_mm=round(pred.mean(), 2),
                                     error_mm=round((pred - obs).mean(), 2),
                                     rms_mm=round(math.sqrt(((pred - obs) ** 2).mean()), 2)))
    t = pd.DataFrame(rows)
    print(t.to_string(index=False))
    Path(a.out).mkdir(parents=True, exist_ok=True)
    t.to_csv(Path(a.out) / "floor_fit_results.csv", index=False)
    pd.DataFrame([dict(wheel=w, stop_delay_ms=round(p[0] * 1000, 2), stop_rate_cps2=round(p[1], 1))
                  for w, p in params.items()]).to_csv(Path(a.out) / "floor_fit_params.csv", index=False)
    # Steady speed: two-point line through the fit set, checked at the test PWM.
    for w in WHEELS:
        pw = sorted({i["pwm"] for i in fit_items})
        v = [np.mean([i[w]["v0"] for i in fit_items if i["pwm"] == p]) for p in pw]
        g = (v[1] - v[0]) / (pw[1] - pw[0]); b = v[0] - g * pw[0]
        tp = test_items[0]["pwm"]; ov = np.mean([i[w]["v0"] for i in test_items])
        print(f"{w}: speed = {g:.3f}*PWM + {b:.1f}; at {tp}: pred {g*tp+b:.0f}, obs {ov:.0f}")


main()
