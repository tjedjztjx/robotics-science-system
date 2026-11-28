"""Figures for the group report. Run: python make_figures.py (writes ../figures/*.pdf)."""
import numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle, FancyArrowPatch
from parking_stats import R, TARGET, TWIN, INNER_MM, CAR_D_MM
plt.rcParams.update({'font.size': 7, 'axes.linewidth': 0.6, 'font.family': 'serif'})
W = 3.35
OUT = '../figures/'

# ---------- Fig 1: setup ----------
fig, ax = plt.subplots(1, 3, figsize=(W, 1.75), gridspec_kw={'width_ratios': [1, 1, 1.15]})
for a_, f, crop, title in [(ax[0], 'frameE.jpg', (120, 980, 0, 800), '(a) start (E)'),
                           (ax[1], 'frameA.jpg', (480, 1140, 60, 740), '(b) parked (A)')]:
    img = plt.imread(f)[crop[0]:crop[1], crop[2]:crop[3]]
    a_.imshow(img); a_.set_axis_off(); a_.set_title(title, fontsize=6.5, pad=2)
s = ax[2]; s.set_aspect('equal'); s.set_axis_off(); s.set_title('(c) metrics', fontsize=6.5, pad=2)
L = 141; T = 25
s.add_patch(Rectangle((-T, -T), L + 2*T, L + 2*T, color='0.15'))
s.add_patch(Rectangle((0, 0), L, L, color='white'))
cx, cy = L/2, L/2
s.add_patch(Circle((cx, cy), 47.5, fill=False, lw=0.8, ec='C0'))
s.plot([cx], [cy + 47.5], 'o', ms=2, color='C3')
s.annotate('', xy=(cx + 8, cy + 47.5), xytext=(cx + 8, -T), arrowprops=dict(arrowstyle='<->', lw=0.6, color='C3'))
s.text(cx + 11, 10, '$a$', color='C3', fontsize=8)
s.annotate('', xy=(0, cy + 52), xytext=(cx, cy + 52), arrowprops=dict(arrowstyle='<->', lw=0.6, color='C2'))
s.text(cx/2 - 4, cy + 56, '$b$', color='C2', fontsize=8)
s.annotate('entry edge', xy=(cx, -T/2), xytext=(cx, -T - 32), ha='center', fontsize=5.5,
           arrowprops=dict(arrowstyle='->', lw=0.5))
s.annotate('', xy=(cx, cy + 30), xytext=(cx, cy - 10), arrowprops=dict(arrowstyle='->', lw=0.8, color='C0'))
s.set_xlim(-T - 5, L + T + 5); s.set_ylim(-T - 40, L + T + 5)
plt.tight_layout(pad=0.2, w_pad=0.3)
fig.savefig(OUT + 'fig_setup.pdf'); fig.savefig(OUT + 'fig_setup.png', dpi=200); plt.close(fig)

# ---------- Fig 2: implementation flow ----------
steps = [('SEARCH', 'drive PWM 60, heading hold;\nstop at 450 mm if no tape'),
         ('EDGE ANGLE', r'$\theta=\arctan(\Delta s_{15}/66\,\mathrm{mm})$ from DN1/DN5 hits'),
         ('BACK', 'reverse 140 mm; heading ref. kept'),
         ('ALIGN*', r'in-place turn to $|\theta|\leq 3^\circ$ (MapPark3 only)'),
         ('MEASURE BOX', 'cross box: inner length $L$ from\nDN2-4 off/on encoder distance'),
         ('PARK ALONG', r'reverse to $L/2$; stop cmd 22 mm early'),
         ('TURN 90 / SIDE', r'turn (lead 26.1$^\circ$), find side, move to $W/2$'),
         ('TURN BACK', 'final heading = entry normal')]
fig, ax = plt.subplots(figsize=(W, 2.55)); ax.set_axis_off()
n = len(steps); h = 1.0
for i, (k, d) in enumerate(steps):
    y = (n - 1 - i) * 1.25
    dashed = k.startswith('ALIGN')
    ax.add_patch(FancyBboxPatch((-0.6, y), 4.2, h, boxstyle='round,pad=0.02,rounding_size=0.15',
                                fc='0.93' if not dashed else 'white', ec='0.2', lw=0.6, ls='--' if dashed else '-'))
    ax.text(1.5, y + h/2, k, ha='center', va='center', fontsize=6, weight='bold')
    ax.text(3.85, y + h/2, d, ha='left', va='center', fontsize=6)
    if i < n - 1:
        ax.annotate('', xy=(1.5, y - 0.25), xytext=(1.5, y), arrowprops=dict(arrowstyle='->', lw=0.6))
ax.annotate('no edge /\ntimeout: FAIL', xy=(-0.6, (n-1)*1.25 + 0.5), xytext=(-2.0, (n-1)*1.25 - 0.9), fontsize=5.5,
            arrowprops=dict(arrowstyle='<-', lw=0.5), ha='center')
ax.set_xlim(-2.9, 11.6); ax.set_ylim(-0.2, n * 1.25)
plt.tight_layout(pad=0.1)
fig.savefig(OUT + 'fig_flow.pdf'); plt.close(fig)

# ---------- Fig 3: parking error, real vs twin ----------
sty = {'A': ('o', 'C0', 'J car, square start (A)'), 'C': ('^', 'C1', 'J car, arbitrary, ALIGN (C)'),
       'E': ('s', 'C2', 'J car, arbitrary, no ALIGN (E)'), 'B': ('o', 'C4', 'X car, square start (B)'),
       'D': ('^', 'C5', 'X car, arbitrary, ALIGN (D)')}
fig, ax = plt.subplots(1, 2, figsize=(W, 2.35), sharey=True)
for k, box in enumerate((14, 18)):
    a_ = ax[k]; ta, tb = TARGET[box]; m = (INNER_MM[box] - CAR_D_MM) / 20
    a_.add_patch(Rectangle((-m, -m), 2*m, 2*m, fill=False, ls=':', lw=0.6, ec='0.4'))
    a_.axhline(0, lw=0.4, c='0.7'); a_.axvline(0, lw=0.4, c='0.7')
    for blk, (mk, col, lab) in sty.items():
        pts = [(r[3]-ta, r[4]-tb) for r in R if r[0] == blk and r[2] == box and r[3] is not None and r[4] is not None]
        if pts:
            p = np.array(pts)
            a_.scatter(p[:, 0], p[:, 1], marker=mk, s=11, facecolor='none' if blk in 'BD' else col,
                       edgecolor=col, lw=0.7, label=lab if k == 0 else None)
    for key, mk, lab in [('sq', '*', 'twin, square start (fit check)'), ('arb', 'P', 'twin, arbitrary (locked)')]:
        a_.scatter(TWIN[(key, box)][0]-ta, TWIN[(key, box)][1]-tb, marker=mk, s=36, c='k', lw=0,
                   label=lab if k == 0 else None, zorder=5)
    a_.set_xlim(-2.6, 2.6)
    a_.set_ylim(-2.6, 2.6); a_.set_title(f'{box} cm box (inside: $\\pm${m:.1f} cm)', fontsize=6.5, pad=2)
    a_.set_xlabel('$a-a^*$ (cm)')
ax[0].set_ylabel('$b-b^*$ (cm)')
fig.legend(loc='lower center', ncol=2, fontsize=6.3, frameon=False, handletextpad=0.2, columnspacing=0.8)
plt.tight_layout(pad=0.2, rect=(0, 0.25, 1, 1))
fig.savefig(OUT + 'fig_parking_error.pdf'); fig.savefig(OUT + 'fig_parking_error.png', dpi=200); plt.close(fig)

# ---------- Fig 4: ablation (11-17) + coast after stop command (11-21) ----------
fig, ax = plt.subplots(1, 2, figsize=(W, 1.7), gridspec_kw={'width_ratios': [1.15, 1]})
var = ['A', 'B', 'C', 'D']
abl = {'14 open (fit)': [-2.83, -2.21, 0.19, 0.27], '14 closed': [-3.28, -2.62, 0.07, 0.07],
       '9.5 closed': [-3.91, -3.42, -0.73, -0.50]}
x = np.arange(4); wdt = 0.26
for i, (lab, v) in enumerate(abl.items()):
    ax[0].bar(x + (i-1)*wdt, v, wdt, label=lab, color=f'C{i}')
ax[0].axhline(0, c='k', lw=0.5); ax[0].set_xticks(x); ax[0].set_xticklabels(var, fontsize=5.5)
ax[0].set_ylabel('twin $-$ real, $a$ (cm)'); ax[0].legend(fontsize=6, frameon=False, loc='upper right', handlelength=1, borderaxespad=0.2)
ax[0].set_ylim(-4.2, 2.3)
ax[0].set_title('(a) ablation, 11-17', fontsize=6.5, pad=2)
mot = ['fwd', 'rev', '90$^\\circ$', 'small\nturn']
real = [25.6, 21.8, 28.45, 24.0]; v1 = [25.5, 23.8, 30.3, 29.6]; v0 = [28.8, 28.8, 39.2, np.nan]
x = np.arange(4)
ax[1].bar(x - 0.27, [100]*4, 0.27, color='0.3', label='real')
ax[1].bar(x, np.array(v0)/real*100, 0.27, color='C7', label='v0')
ax[1].bar(x + 0.27, np.array(v1)/real*100, 0.27, color='C3', label='v1')
ax[1].set_xticks(x); ax[1].set_xticklabels(mot, fontsize=5.5); ax[1].set_ylim(0, 190)
ax[1].set_ylabel('coast, % of real'); ax[1].legend(fontsize=6, frameon=False, ncol=3, loc='upper center', handlelength=0.8, columnspacing=0.4, handletextpad=0.3)
ax[1].set_title('(b) coast, 11-21', fontsize=6.5, pad=2)
plt.tight_layout(pad=0.2, w_pad=0.6)
fig.savefig(OUT + 'fig_ablation_coast.pdf'); fig.savefig(OUT + 'fig_ablation_coast.png', dpi=200); plt.close(fig)
print('ok')
