"""Speed figure: (a) twin speed sweep of MapPark3b (DigitalTwin_MapPark3_SpeedSweep, 2026-11-26, controller constants
fixed at their PWM-60 values); (b) real J car 14 cm box, mean +- SD (n=5)
against the locked twin prediction. (a) uses max(|x|,|y|) of the robot centre, which matches the square success limit. Run: python make_speed_figure.py <sweep sim_measurements folder>"""
import sys, csv, glob, re, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams.update({'font.size': 7, 'axes.linewidth': 0.6, 'font.family': 'serif'})
root = sys.argv[1] if len(sys.argv) > 1 else '../../../twin_speed_sweep/results/sim_measurements'
CAP = 60.0
fig, ax = plt.subplots(1, 2, figsize=(3.35, 1.85), gridspec_kw={'width_ratios': [1.2, 1]})
rows = []
for f in glob.glob(root + '/*/sim_mappark_trials.csv'):
    pwm = int(re.search(r'pwm(\d+)', f).group(1))
    for r in csv.DictReader(open(f)):
        e = max(abs(float(r['rest_x_from_centre_mm'])), abs(float(r['rest_y_from_centre_mm'])))  # square box: max-axis error
        rows.append((pwm, float(r['box_cm']), e, r['inside'] == 'yes'))
pwms = sorted(set(r[0] for r in rows))
for k, (box, col, dx) in enumerate([(14.0, 'C0', -1.5), (18.0, 'C1', 1.5)]):
    for p in pwms:
        e = np.array([r[2] for r in rows if r[0] == p and r[1] == box])
        ins = sum(r[3] for r in rows if r[0] == p and r[1] == box)
        ax[0].scatter(np.full(len(e), p + dx), np.minimum(e, CAP), s=5, c=col, alpha=0.6, lw=0,
                      label=f'{int(box)} cm box' if p == pwms[0] else None)
        ax[0].plot([p + dx - 1.2, p + dx + 1.2], [np.median(e)] * 2, c='k', lw=0.8)
        ax[0].text(p + dx, CAP + 3 + 5 * k, f'{ins}', ha='center', fontsize=6, color=col)
ax[0].axvline(60, ls=':', c='0.5', lw=0.6)
ax[0].axhline(23, ls='--', c='C0', lw=0.5); ax[0].axhline(45, ls='--', c='C1', lw=0.5)
ax[0].set_ylim(0, CAP + 14); ax[0].set_xticks(pwms)
ax[0].set_xlabel('drive PWM'); ax[0].set_ylabel('twin: max(|x|,|y|) (mm)')
ax[0].legend(fontsize=6, frameon=False, loc='upper left', bbox_to_anchor=(0.0, 0.88))
ax[0].set_title('(a) twin sweep (inside /9)', fontsize=6, pad=2)
# (b) real J car, 14 cm box, square start: 11-26 PWM 50 / 80 (locked predictions) and 11-21 block A (PWM 60)
REAL = {50: ([15.2, 15.3, 14.9, 14.6, 14.7], [6.3, 6.0, 6.4, 6.5, 6.2]),
        60: ([14.7, 14.6, 14.5, 14.4, 14.8], [7.1, 7.6, 7.4, 7.5, 7.6]),
        80: ([12.2, 11.4, 11.4, 12.3, 11.6], [11.1, 10.7, 10.7, 10.5, 10.4])}
TWIN_SQ = {50: (15.53, 6.11), 60: (14.29, 7.68), 80: (13.51, 11.21)}   # twin, d 250, angle 0, contact 0
A_T, B_T = 14.30, 7.05
for k, (lab, col, idx, tgt, dx) in enumerate([('$a-a^*$', 'C3', 0, A_T, -1.2), ('$b-b^*$', 'C2', 1, B_T, 1.2)]):
    p = np.array(sorted(REAL)); m = np.array([np.mean(REAL[q][idx]) - tgt for q in p])
    sd = np.array([np.std(REAL[q][idx], ddof=1) for q in p])
    ax[1].errorbar(p + dx, m, yerr=sd, fmt='o', ms=3, c=col, capsize=2, lw=0.7, label=lab + ' real')
    ax[1].plot(p + dx, [TWIN_SQ[q][idx] - tgt for q in p], 'x--', ms=4, c=col, lw=0.6, label=lab + ' twin')
ax[1].axhline(0, c='0.6', lw=0.5); ax[1].set_xticks([50, 60, 80])
ax[1].set_xlabel('drive PWM'); ax[1].set_ylabel('error (cm)')
ax[1].legend(fontsize=6, frameon=False, loc='upper left', ncol=1, handlelength=1.5)
ax[1].set_title('(b) real J car, 14 cm box', fontsize=6, pad=2)
plt.tight_layout(pad=0.2, w_pad=0.4)
fig.savefig('../figures/fig_speed.pdf'); fig.savefig('../figures/fig_speed.png', dpi=200)
for p in pwms:
    for box in (14.0, 18.0):
        e = [r[2] for r in rows if r[0] == p and r[1] == box]
        print(p, box, 'median %.1f mm, inside %d/%d' % (np.median(e), sum(r[3] for r in rows if r[0] == p and r[1] == box), len(e)))
