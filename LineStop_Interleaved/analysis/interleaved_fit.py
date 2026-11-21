"""Fit stop and speed parameters on PWM 80 and 160 of the interleaved batch, encoders only.

PWM 100 and 140 are not used for fitting. Written before the tape readings arrived.
Stop model per wheel, as in LineStop/analysis/floor_fit.py: delay d, then constant deceleration S.
Speed model per wheel: straight line through the PWM 80 and PWM 160 mean speeds.
"""
import math
import re
from pathlib import Path

import numpy as np
import pandas as pd

MM = 2 * math.pi * 16.0 / 358.3
PRE_MS = 200
ROOT = Path(__file__).resolve().parent.parent
FOLDER = ROOT / "measurements" / "20261105_interleaved"
OUT = ROOT / "analysis" / "output"
OUT.mkdir(exist_ok=True)
WHEELS = {"L": "left_encoder_count", "R": "right_encoder_count"}
FIT_PWM = (80, 160)

log = (FOLDER / "events.log").read_text(errors="replace")
pwm_of = {int(a): int(b) for a, b in re.findall(r"#TRIAL_CONFIG,(\d+),.*?drive_pwm=(\d+)", log)}
df = pd.read_csv(FOLDER / "linestop_snapshots.csv")
items = []
for n, g in df.groupby("trial_num"):
    g = g.sort_values("sample_num")
    st = g[g.state == "STOPPING"]
    t0 = st.timestamp_ms.iloc[0]
    pre = g[(g.timestamp_ms <= t0) & (g.timestamp_ms >= t0 - PRE_MS) & (g.state != "BASELINE")]
    it = {"trial": int(n), "pwm": pwm_of[int(n)]}
    for w, c in WHEELS.items():
        dt = (pre.timestamp_ms.iloc[-1] - pre.timestamp_ms.iloc[0]) / 1000
        it[w] = {"v0": (pre[c].iloc[-1] - pre[c].iloc[0]) / dt,
                 "t": (st.timestamp_ms.values - t0) / 1000,
                 "c": (st[c].values - st[c].iloc[0]).astype(float)}
    items.append(it)


def model(t, v0, d, s):
    tau = np.clip(t - d, 0, v0 / s)
    return v0 * np.minimum(t, d) + v0 * tau - s * tau ** 2 / 2


def fit(sub, w):
    def sse(d, s):
        return sum(((model(i[w]["t"], i[w]["v0"], d, s) - i[w]["c"]) ** 2).sum() for i in sub)
    n = sum(len(i[w]["t"]) for i in sub)
    dc, sc, dw, sw = 0.1, 8000.0, 0.1, 7500.0
    for _ in range(4):
        e, dc, sc = min((sse(d, s), d, s) for d in np.linspace(max(dc - dw, 0), dc + dw, 21)
                        for s in np.linspace(max(sc - sw, 500), sc + sw, 21))
        dw, sw = dw / 5, sw / 5
    return dc, sc, math.sqrt(e / n)


fit_items = [i for i in items if i["pwm"] in FIT_PWM]
rows, params = [], []
for w in WHEELS:
    d, s, rms = fit(fit_items, w)
    v = {p: np.mean([i[w]["v0"] for i in items if i["pwm"] == p]) for p in sorted({i["pwm"] for i in items})}
    gain = (v[160] - v[80]) / 80
    icpt = v[80] - gain * 80
    params.append(dict(wheel=w, stop_delay_ms=round(d * 1000, 1), stop_rate_cps2=round(s, 0),
                       fit_rms_mm=round(rms * MM, 2), gain_cps_per_pwm=round(gain, 3), intercept_cps=round(icpt, 1)))
    for p in sorted(v):
        sub = [i for i in items if i["pwm"] == p]
        obs = np.array([i[w]["c"][-1] for i in sub]) * MM
        pred_v0 = np.array([i[w]["v0"] * d + i[w]["v0"] ** 2 / (2 * s) for i in sub]) * MM
        line = gain * p + icpt
        rows.append(dict(wheel=w, pwm=p, n=len(sub), role="fit" if p in FIT_PWM else "check",
                         speed_obs=round(v[p]), speed_line=round(line),
                         coast_obs_mm=round(obs.mean(), 1), coast_sd=round(obs.std(ddof=1), 1),
                         coast_median_mm=round(float(np.median(obs)), 1),
                         coast_pred_given_speed_mm=round(pred_v0.mean(), 1),
                         coast_pred_line_speed_mm=round((line * d + line ** 2 / (2 * s)) * MM, 1)))
pd.DataFrame(params).to_csv(OUT / "fit_params.csv", index=False)
pd.DataFrame(rows).to_csv(OUT / "encoder_check.csv", index=False)
print(pd.DataFrame(params).to_string(index=False))
print(pd.DataFrame(rows).to_string(index=False))
