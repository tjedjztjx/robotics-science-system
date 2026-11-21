"""Reflectance edge profile: mean reading per position, threshold crossing, check points.

record_map.csv lists every record: part, record_num, round, kind, position_mm, use, note.
Only use=yes records enter the analysis. Check points are never used to build the profile.
Usage: python analysis/edge_profile_analysis.py
"""
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
M = ROOT / "measurements"
FOLD = {"part1": "20261105_edge_profile", "part2": "20261105_edge_profile_part2",
        "black": "20261105_edge_profile_black_control"}
THR = {"dn2": 1981, "dn3": 1418, "dn4": 2054}
CH = list(THR)
OUT = ROOT / "analysis" / "edge_profile_output"
OUT.mkdir(exist_ok=True)

m = pd.read_csv(ROOT / "analysis" / "record_map.csv")
rows = []
for part, g in m.groupby("part"):
    s = pd.read_csv(M / FOLD[part] / "profile_samples.csv")
    means = s.groupby("record_num")[CH].mean()
    sds = s.groupby("record_num")[CH].std()
    for _, r in g.iterrows():
        if r.record_num not in means.index:
            continue
        d = r.to_dict()
        for c in CH:
            d[c], d[c + "_sd"] = means.at[r.record_num, c], sds.at[r.record_num, c]
        rows.append(d)
t = pd.DataFrame(rows)
t.to_csv(OUT / "record_means.csv", index=False)
u = t[t.use == "yes"]


def crossing(pos, val, thr):
    """First upward crossing of thr, linear between neighbouring positions."""
    o = np.argsort(pos)
    p, v = np.array(pos)[o], np.array(val)[o]
    for i in range(len(p) - 1):
        if v[i] < thr <= v[i + 1]:
            return p[i] + (thr - v[i]) / (v[i + 1] - v[i]) * (p[i + 1] - p[i])
    return np.nan


fit = u[u.kind == "fit"]
print("Controls (DN2/DN3/DN4 mean):")
print(t[t.kind.str.contains("control")][["part", "record_num", "kind", "use", "dn2", "dn3", "dn4"]].round(0).to_string(index=False))
print("\nWithin-record SD, mean over fit records:", fit[[c + "_sd" for c in CH]].mean().round(1).to_dict())
print("\nThreshold crossing position per round (mm):")
cr = []
for rd, g in fit.groupby("round"):
    x = {c: crossing(g.position_mm, g[c], THR[c]) for c in CH}
    x["round"] = rd
    x["first_mm"] = min(x[c] for c in CH)
    cr.append(x)
cr = pd.DataFrame(cr).set_index("round")
print(cr.round(1).to_string())
cr.round(2).to_csv(OUT / "threshold_crossing.csv")

prof = fit.groupby("position_mm")[CH].mean()
prof.round(1).to_csv(OUT / "mean_profile.csv")
print("\nMean profile:\n", prof.round(0).to_string())
print("\nTransition, whole-profile white and black ends: position span from 10% to 90% of (max-min) per channel (mm):")
for c in CH:
    lo, hi = prof[c].min(), prof[c].max()
    a = crossing(prof.index, prof[c], lo + .1 * (hi - lo))
    b = crossing(prof.index, prof[c], lo + .9 * (hi - lo))
    print(c, round(a, 1), round(b, 1), "width", round(b - a, 1))

print("\nCheck points: leave each round out, predict from the other rounds' mean profile")
out = []
for _, r in u[u.kind == "check"].iterrows():
    other = fit[fit["round"] != r["round"]].groupby("position_mm")[CH].mean()
    for c in CH:
        pred = np.interp(r.position_mm, other.index, other[c])
        out.append(dict(round=r["round"], pos=r.position_mm, ch=c, obs=r[c], pred=pred, err=pred - r[c]))
o = pd.DataFrame(out)
o.round(1).to_csv(OUT / "check_points.csv", index=False)
print(o.groupby(["pos", "ch"]).agg(obs=("obs", "mean"), pred=("pred", "mean"), rms=("err", lambda e: float(np.sqrt((e ** 2).mean())))).round(0).to_string())
print("Overall RMS error (reading units):", round(float(np.sqrt((o.err ** 2).mean())), 0))
