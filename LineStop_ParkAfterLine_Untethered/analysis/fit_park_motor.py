"""Fit per-wheel delay + slew parameters for the parking twin (MOTOR_SET park_v1).

Fitting data ONLY: J's car, open loop, 14 cm box, 2026-11-17, flash session s007
(LineStop_ParkAfterLine_Untethered/measurements/20261117_jcar_park14_b/s007), 5 trials.
Each trial has three command segments: DRIVE (0 -> PWM 120), LINE_SLOW (120 -> 60), PARK_STOP (60 -> 0).
For each segment and wheel the speed model is the twin's DELAY_SLEW: speed stays at v0 for d ms, then
moves toward vt at a constant rate r (counts/s^2). Cumulative counts are fitted by grid search (all 5
trials pooled, timestamps relative to the segment's #CMD time). v0 of a segment = fitted vt of the one
before. Output: park_motor_fit.csv + printed table.
"""
import csv
import re
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
S = HERE.parent / 'measurements' / '20261117_jcar_park14_b' / 's007'
rows = pd.read_csv(S / 'linestop_snapshots.csv')
cmds = {}
for line in (S / 'events.log').read_text().splitlines():
    m = re.match(r'#CMD,(\d+),(DRIVE|LINE_SLOW|PARK_STOP),(\d+),', line)
    if m:
        cmds.setdefault(int(m.group(1)), {})[m.group(2)] = int(m.group(3))


def counts_model(t, v0, vt, d, r):
    """Counts travelled t ms after the command (vectorised)."""
    t = np.asarray(t, float) / 1000.0
    d = d / 1000.0
    dv = vt - v0
    ts = abs(dv) / r if r > 0 else 0.0  # slew duration
    s = np.sign(dv)
    c = np.where(t <= d, v0 * t, 0.0)
    t1 = t - d
    in_slew = (t > d) & (t1 <= ts)
    c = np.where(in_slew, v0 * d + v0 * t1 + 0.5 * s * r * t1 ** 2, c)
    after = (t > d) & (t1 > ts)
    c = np.where(after, v0 * d + v0 * ts + 0.5 * s * r * ts ** 2 + vt * (t1 - ts), c)
    return c


def segment_points(seg, nxt, wheel):
    col = f'{wheel}_encoder_count'
    ts, cs = [], []
    for trial, c in cmds.items():
        g = rows[rows.trial_num == trial]
        t0 = c[seg]
        t1 = c[nxt] if nxt else t0 + 2000
        base = g[g.timestamp_ms <= t0][col].iloc[-1]
        base_t = g[g.timestamp_ms <= t0].timestamp_ms.iloc[-1]
        sel = g[(g.timestamp_ms > t0) & (g.timestamp_ms <= t1)]
        # count at command time: base row is at most ~10 ms before; correct with the speed then
        ts += list(sel.timestamp_ms - t0)
        cs += list(sel[col] - base)
        ts.append(base_t - t0); cs.append(0)
    return np.array(ts, float), np.array(cs, float)


def fit(t, c, v0, vt_grid, d_grid, r_grid):
    best = None
    for vt in vt_grid:
        for d in d_grid:
            for r in r_grid:
                e = counts_model(t, v0, vt, d, r) - c
                sse = float(np.sum(e * e))
                if best is None or sse < best[0]:
                    best = (sse, vt, d, r)
    sse, vt, d, r = best
    return dict(vt=vt, d=d, r=r, rms=np.sqrt(sse / len(t)), n=len(t))


out = []
for wheel in ('left', 'right'):
    # 1) start: 0 -> 120. vt from the last 300 ms before LINE_SLOW.
    t, c = segment_points('DRIVE', 'LINE_SLOW', wheel)
    v120 = []
    for trial, cc in cmds.items():
        g = rows[(rows.trial_num == trial) & (rows.timestamp_ms <= cc['LINE_SLOW'])].tail(31)
        v120.append((g[f'{wheel}_encoder_count'].iloc[-1] - g[f'{wheel}_encoder_count'].iloc[0])
                    / (g.timestamp_ms.iloc[-1] - g.timestamp_ms.iloc[0]) * 1000)
    vt = float(np.mean(v120))
    f1 = fit(t, c, 0.0, [vt], np.arange(0, 160, 2), np.arange(2000, 30001, 250))
    f1['vt'] = vt
    # 2) slow: 120 -> 60, vt60 free.
    t, c = segment_points('LINE_SLOW', 'PARK_STOP', wheel)
    f2 = fit(t, c, vt, np.arange(500, 1101, 10), np.arange(0, 120, 2), np.arange(2000, 20001, 250))
    # 3) stop: from the speed at PARK_STOP. That speed = model end of segment 2, per trial it varies;
    #    use the pooled fitted vt60 as v0 (segment 2 mostly settles before the stop, check in output).
    t, c = segment_points('PARK_STOP', None, wheel)
    f3 = fit(t, c, f2['vt'], [0.0], np.arange(0, 160, 2), np.arange(1000, 20001, 250))
    for name, f in (('start_0_to_120', f1), ('slow_120_to_60', f2), ('stop_60_to_0', f3)):
        out.append(dict(wheel=wheel, segment=name, v_target_cps=round(f['vt'], 1), delay_ms=f['d'],
                        rate_cps2=f['r'], rms_counts=round(f['rms'], 2), n_points=f['n']))

df = pd.DataFrame(out)
print(df.to_string(index=False))
df.to_csv(HERE / 'park_motor_fit.csv', index=False)
