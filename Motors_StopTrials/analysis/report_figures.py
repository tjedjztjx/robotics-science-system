"""Figures for the individual report (motor stop response). Reads raw data and saved fits only.

Usage (from Motors_StopTrials/analysis):
    python report_figures.py --root "../.." --out report_figures

Figure 1  fig_stop_speed.pdf : wheels-clear speed after the zero-PWM command (mean of n = 5
          per PWM, +-1 SD band), with the delay+slew model fitted on PWM 80 + 160 only and
          the first-order model, both evaluated on PWM 120 (held out).
Figure 2  fig_coast.pdf : distance travelled after the zero-PWM command versus pre-stop
          speed. Wheels-clear per-trial points (fit, held-out, extrapolation) with the frozen
          wheels-clear model curve; on-floor means +-1 SD (LineStop batches) with the
          on-floor fit from LineStop/analysis/review_20261105/floor_fit_params.csv.
Distances use 2*pi*16 mm / 358.3 counts = 0.2806 mm per count (course value, wheel radius 16 mm).
"""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import stop_models as sm

MM = 2 * np.pi * 16.0 / 358.3
plt.rcParams.update({"font.size": 7, "font.family": "sans-serif", "axes.linewidth": 0.6,
                     "lines.linewidth": 1.0, "legend.fontsize": 6, "legend.frameon": False})
C = {80: "#2a78d6", 120: "#d6452a", 160: "#1b9e6a"}


def mirrored(traces):
    out = []
    for tr in traces:
        s = np.sign(tr["v0"])
        out.append(dict(tr, v0=tr["v0"] * s, v=tr["v"] * s, coast=tr["coast"] * s))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=Path("../.."))
    ap.add_argument("--out", type=Path, default=Path("report_figures"))
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    meas = a.root / "Motors_StopTrials" / "measurements"
    fits = pd.read_csv(Path("stop_analysis_output") / "stop_model_fits.csv")
    P = {}
    for w in ("left", "right"):
        r = fits[(fits.wheel == w) & (fits.model == "delay+slew")].iloc[0]
        f = fits[(fits.wheel == w) & (fits.model == "first-order")].iloc[0]
        P[w] = dict(ds=(r.d_ms / 1000, r.S_cps2), fo=(f.tau_ms / 1000,))

    base = sm.load_traces([meas / f"20261021_pwm{p:03d}" for p in (80, 120, 160)])

    # ---------------- Figure 1
    fig, axs = plt.subplots(1, 2, figsize=(3.45, 1.62), sharey=True)
    for ax, w in zip(axs, ("left", "right")):
        for pwm in (80, 120, 160):
            tr = [t for t in base if t["wheel"] == w and t["pwm"] == pwm]
            k = min(len(t["v"]) for t in tr)
            tm = np.mean([(t["t_a"][:k] + t["t_b"][:k]) / 2 for t in tr], axis=0) * 1000
            V = np.array([t["v"][:k] for t in tr]) * MM
            m, s = V.mean(0), V.std(0, ddof=1)
            ax.fill_between(tm, m - s, m + s, color=C[pwm], alpha=0.25, lw=0)
            ax.plot(tm, m, ".", ms=2, color=C[pwm], label=f"PWM {pwm}" + (" (held out)" if pwm == 120 else ""))
            pr = np.mean([sm.predicted_speeds("delay+slew", t, P[w]["ds"])[:k] for t in tr], 0) * MM
            ax.plot(tm, pr, "-", color=C[pwm], lw=0.9)
            if pwm == 120:
                pf = np.mean([sm.predicted_speeds("first-order", t, P[w]["fo"])[:k] for t in tr], 0) * MM
                ax.plot(tm, pf, ":", color="k", lw=0.9, label="first-order (120)")
        ax.set_xlim(-5, 500)
        ax.set_ylim(-20, 650)
        ax.text(0.97, 0.95, f"{w} wheel", transform=ax.transAxes, ha="right", va="top")
        ax.tick_params(width=0.5, length=2)
    axs[0].set_ylabel("wheel speed (mm/s)")
    axs[0].plot([], [], "-", color="0.4", label="delay+slew (fit on 80+160)")
    h, l = axs[0].get_legend_handles_labels()
    fig.legend(h, l, loc="upper center", ncol=3, handlelength=1.4, markerscale=2.5,
               columnspacing=0.8, fontsize=5.6)
    fig.supxlabel("time after zero-PWM command (ms)", fontsize=7, y=0.02)
    fig.tight_layout(pad=0.3, w_pad=0.4, rect=(0, 0.02, 1, 0.82))
    fig.savefig(a.out / "fig_stop_speed.pdf")
    fig.savefig(a.out / "fig_stop_speed.png", dpi=200)

    # ---------------- Figure 2
    ext = mirrored(sm.load_traces([meas / "20261022_pwm060_b", meas / "20261022_pwm200_b",
                                   meas / "20261022_pwm120_rev"]))
    fig, ax = plt.subplots(figsize=(3.45, 1.72))
    vgrid = np.linspace(0, 2300, 200)
    groups = [("fit (80, 160)", [t for t in base if t["pwm"] in (80, 160)], "o", "none"),
              ("held out (120)", [t for t in base if t["pwm"] == 120], "o", "full"),
              ("extrapolation (60, 200, -120)", ext, "^", "none")]
    for w, col in (("left", "#2a78d6"), ("right", "#d6452a")):
        d, S = P[w]["ds"]
        ax.plot(vgrid * MM, (vgrid * d + vgrid ** 2 / (2 * S)) * MM, "-", color=col, lw=0.9,
                label="wheels-clear model" if w == "left" else None)
        for name, tr, mk, fill in groups:
            tt = [t for t in tr if t["wheel"] == w]
            ax.plot([t["v0"] * MM for t in tt], [t["coast"] * MM for t in tt], mk, ms=2.6,
                    mew=0.6, color=col, mfc=col if fill == "full" else "none",
                    label=None)
    # floor
    ff = pd.read_csv(a.root / "LineStop" / "analysis" / "review_20261105" / "floor_fit_params.csv")
    fr = pd.read_csv(a.root / "LineStop" / "analysis" / "review_20261105" / "floor_fit_results.csv")
    fr = fr[fr.params == "floor_fit"]
    ic = pd.read_csv(a.root / "LineStop_Interleaved" / "analysis" / "output" / "encoder_check.csv")
    for wk, col in (("L", "#2a78d6"), ("R", "#d6452a")):
        r = ff[ff.wheel == wk].iloc[0]
        d, S = r.stop_delay_ms / 1000, r.stop_rate_cps2
        ax.plot(vgrid * MM, (vgrid * d + vgrid ** 2 / (2 * S)) * MM, "--", color=col, lw=0.8,
                label="on-floor fit" if wk == "L" else None)
        q = fr[fr.wheel == wk]
        ax.errorbar(q.v0 * MM, q.obs_coast_mm, yerr=q.obs_sd, fmt="s", ms=2.6, mew=0.6, color=col,
                    mfc="white", elinewidth=0.6, capsize=1.2,
                    label=None)
        q = ic[ic.wheel == wk]
        ax.errorbar(q.speed_obs * MM, q.coast_obs_mm, yerr=q.coast_sd, fmt="D", ms=2.4, mew=0.6,
                    color=col, mfc="white", elinewidth=0.6, capsize=1.2,
                    label=None)
    ax.set_xlabel("speed before zero-PWM command (mm/s)")
    ax.set_ylabel("travel after command (mm)")
    ax.set_xlim(150, 660)
    ax.set_ylim(0, 135)
    ax.tick_params(width=0.5, length=2)
    from matplotlib.lines import Line2D
    k = dict(ls="none", color="k", ms=3, mew=0.6)
    hm = [Line2D([], [], marker="o", mfc="none", **k), Line2D([], [], marker="o", **k),
          Line2D([], [], marker="^", mfc="none", **k), Line2D([], [], marker="s", mfc="white", **k),
          Line2D([], [], marker="D", mfc="white", **k)]
    lm = ["clear, fit (80, 160)", "clear, held out (120)", "clear, extrap. (60, 200, -120)",
          "floor, batch n=10 (+-SD)", "floor, interleaved n=5"]
    leg = ax.legend(hm, lm, loc="upper left", fontsize=5.4, handlelength=1.0)
    ax.add_artist(leg)
    ax.legend(loc="lower right", fontsize=5.4, handlelength=1.8,
              title="blue = left, red = right", title_fontsize=5.4)
    fig.tight_layout(pad=0.3)
    fig.savefig(a.out / "fig_coast.pdf")
    fig.savefig(a.out / "fig_coast.png", dpi=200)

    # numbers quoted in the report
    rows = []
    for w in ("left", "right"):
        d, S = P[w]["ds"]
        for pwm in (60, 80, 120, 160, 200, -120):
            tt = [t for t in (base + ext) if t["wheel"] == w and t["pwm"] == pwm]
            v0 = np.mean([t["v0"] for t in tt])
            c = np.array([t["coast"] for t in tt])
            pred = v0 * d + v0 ** 2 / (2 * S)
            rows.append(dict(wheel=w, pwm=pwm, n=len(tt), v0_mm_s=v0 * MM, coast_mm=c.mean() * MM,
                             coast_sd_mm=c.std(ddof=1) * MM, pred_mm=pred * MM,
                             delay_share=v0 * d / pred))
    pd.DataFrame(rows).round(2).to_csv(a.out / "report_numbers.csv", index=False)
    print(pd.DataFrame(rows).round(2).to_string(index=False))


if __name__ == "__main__":
    main()
