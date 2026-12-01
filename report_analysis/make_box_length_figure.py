"""Figure X2 (single column): robot-measured minus true box inner length, X car, with J car for reference.
Usage: python fig_b_only.py <out_dir containing xue_box_size.csv> """
import sys
from pathlib import Path
import numpy as np, pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams.update({"font.size": 7, "font.family": "serif", "axes.linewidth": 0.6})
OUT = Path(sys.argv[1])
TRUE_INNER = {9.5: 95.5, 14: 141.0, 18: 184.6}
J_INNER = {9.5: 95.7, 14: 141.2, 18: 184.3}  # J car, 11-19 LineStop_BoxSize_Untethered test (diag_20261119)
J_1121_14 = [138.5, 138.6, 140.8]  # J car 11-21 BOX_SIZE block means, 141 mm box: A, C, E (logs)
bx = pd.read_csv(OUT / "xue_box_size.csv"); g = bx[bx.included]
fig, ax = plt.subplots(figsize=(2.9, 1.4), dpi=300)
mk = {"s026": ("o", "C0", "X car B"), "s032": ("^", "C1", "X car D")}
for s, gg in g.groupby("session"):
    m_, c_, lab = mk[s]; off = -2.5 if s == "s026" else 2.5
    ax.plot(gg.box_cm.map(TRUE_INNER) + off, gg.inner_mm - gg.box_cm.map(TRUE_INNER), m_, mfc="none", mec=c_, ms=4, ls="none", label=lab)
jt = [TRUE_INNER[k] for k in J_INNER]
ax.plot(jt, np.array([J_INNER[k] for k in J_INNER]) - np.array(jt), "kx", ms=5, label="J 11-19")
ax.plot([141.0 - 6] * 3, np.array(J_1121_14) - 141.0, "k+", ms=5, label="J 11-21")
ax.axhline(0, color="k", lw=0.8)
ax.set_xticks(jt); ax.set_xticklabels(["95.5", "141.0", "184.6"])
ax.set_xlim(80, 200); ax.set_ylim(-5.5, 2.8)
ax.set_xlabel("True box inner length (mm)"); ax.set_ylabel("meas. − true (mm)")
ax.tick_params(labelsize=6.5); ax.grid(alpha=0.25)
ax.legend(fontsize=6.5, loc="lower left", bbox_to_anchor=(0, 1.0), ncol=4, frameon=False, handletextpad=0.2, columnspacing=0.5)
fig.tight_layout(); fig.savefig(OUT / "fig_box_length.pdf"); fig.savefig(OUT / "fig_box_length.png", dpi=200)
