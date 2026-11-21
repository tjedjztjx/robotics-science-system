"""Fit the RAMP motor model for the parking twin (MOTOR_SET park_v1), per wheel.

Fitting data ONLY: J's car, open loop, 14 cm box, 2026-11-17, session s007 (5 trials,
LineStop_ParkAfterLine_Untethered/measurements/20261117_jcar_park14_b/s007).

Model (one wheel), 1 ms steps:
  1. transport delay: the PWM the middleware acts on is the command issued DELAY ms earlier;
  2. ramp: the applied PWM moves toward that command at RAMP PWM/s (the 11-12 brake test showed
     the middleware changes PWM at a fixed rate; a reverse target did not shorten the slow-down);
  3. speed = piecewise-linear map through (0, 0), (60, v60), (120, v120) (counts/s), the two settled
     floor speeds measured in this same data; above 120 the 60-120 slope continues;
  4. breakaway: a wheel at rest starts only when applied PWM >= BREAKAWAY (static friction; the
     11-05 sweep found left no motion up to 35-40, right up to 15-20).
Free per wheel: DELAY, RAMP, BREAKAWAY (grid search, all 5 trials pooled, error on cumulative counts
at every logged row from the DRIVE command to the end of the trial).
"""
import re
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
S = HERE.parent / 'measurements' / '20261117_jcar_park14_b' / 's007'
rows = pd.read_csv(S / 'linestop_snapshots.csv')
cmds = {}
for line in (S / 'events.log').read_text().splitlines():
    m = re.match(r'#CMD,(\d+),(DRIVE|LINE_SLOW|PARK_STOP),(\d+),\d+,(-?\d+),', line)
    if m:
        cmds.setdefault(int(m.group(1)), []).append((int(m.group(3)), int(m.group(4))))

# settled speeds from this data (same as fit_park_motor.py)
STEADY = {'left': (810.0, 1522.0), 'right': (870.0, 1544.0)}  # counts/s at PWM 60, 120

D = np.arange(0, 81, 5.0)
R = np.arange(150, 901, 25.0)
B = np.arange(0, 61, 5.0)
DD, RR, BB = [a.ravel() for a in np.meshgrid(D, R, B, indexing='ij')]


def simulate(trial, wheel, n_ms):
    """Cumulative counts (grid x n_ms) from the DRIVE command at t = 0."""
    v60, v120 = STEADY[wheel]
    g = (v120 - v60) / 60.0
    seq = cmds[trial]
    t0 = seq[0][0]
    cmd_t = np.array([t - t0 for t, _ in seq], float)
    cmd_p = np.array([p for _, p in seq], float)
    applied = np.zeros_like(DD)
    moving = np.zeros(DD.shape, bool)
    counts = np.zeros(DD.shape)
    out = np.zeros((DD.size, n_ms))
    for ms in range(n_ms):
        # command acted on: latest issued at or before ms - delay
        k = np.searchsorted(cmd_t, ms - DD, side='right') - 1
        target = np.where(k >= 0, cmd_p[np.clip(k, 0, None)], 0.0)
        step = RR / 1000.0
        applied = np.where(applied < target, np.minimum(applied + step, target),
                           np.maximum(applied - step, target))
        speed = np.where(applied <= 60, applied * (v60 / 60.0), v60 + g * (applied - 60))
        speed = np.maximum(speed, 0.0)
        moving = np.where(moving, speed > 0, applied >= BB)
        speed = np.where(moving, speed, 0.0)
        counts = counts + speed / 1000.0
        out[:, ms] = counts
    return out


res = {}
for wheel in ('left', 'right'):
    col = f'{wheel}_encoder_count'
    sse = np.zeros(DD.size)
    npts = 0
    for trial in cmds:
        t0 = cmds[trial][0][0]
        g = rows[rows.trial_num == trial]
        base = g[g.timestamp_ms <= t0][col].iloc[-1]
        sel = g[g.timestamp_ms > t0]
        tt = (sel.timestamp_ms - t0).to_numpy()
        cc = (sel[col] - base).to_numpy(float)
        sim = simulate(trial, wheel, int(tt.max()) + 1)
        e = sim[:, tt] - cc
        sse += np.sum(e * e, axis=1)
        npts += len(tt)
    i = int(np.argmin(sse))
    v60, v120 = STEADY[wheel]
    res[wheel] = dict(delay_ms=DD[i], ramp_pwm_per_s=RR[i], breakaway_pwm=BB[i],
                      v60_cps=v60, v120_cps=v120,
                      rms_counts=round(float(np.sqrt(sse[i] / npts)), 2), n_points=npts)
    print(wheel, res[wheel], flush=True)

pd.DataFrame(res).T.to_csv(HERE / 'park_ramp_fit.csv')
