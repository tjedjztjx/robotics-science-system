r"""Diagnostic 2026-11-19 (J's car, v2_box95): why is the twin's a ~3 mm short?

Usage: python diag_scale_trigger.py <dump session folder sNNN> manual_readings_20261119.csv

Per trial: hand total travel = d0 (start bumper slit -> tape near edge, column d0_cm) + a (tape near edge -> bumper slit
at rest). Encoder total = mean(dL, dR) x 0.2806 mm/count (first row -> last row). Trigger = first SLOWING row.
  r = hand total / encoder total            (twin assumes 1.000)
  trigger_past_edge = enc_to_trigger * r - d0 (bumper slit past the tape near edge at the first SLOWING row,
                                               i.e. including the travel during the 2-sample confirmation)
Pass rule for r (fixed before the run): 1.000 lies inside the 95 % CI (t) of the mean.
trigger_past_edge has no pass rule here: it is compared afterwards with a twin run from the same d0
(the twin's equivalent number), and with the same quantity on Xue's car if available.
"""
import csv, statistics as st, sys
from pathlib import Path
MM = 2 * 3.14159265 * 16.0 / 358.3
T95 = {3: 4.303, 4: 3.182, 5: 2.776, 6: 2.571, 7: 2.447, 8: 2.365, 9: 2.306, 10: 2.262, 11: 2.228, 12: 2.201}
sess, man = Path(sys.argv[1]), sys.argv[2]
rows = {}
with open(sess / 'linestop_snapshots.csv', encoding='utf-8') as f:
    for r in csv.DictReader(f):
        rows.setdefault(int(r['trial_num']), []).append(r)
with open(man, encoding="utf-8-sig") as f:
    f = (l for l in f if not l.startswith("#"))
    hand = {int(r['trial']): r for r in csv.DictReader(f) if r['a_cm'].strip()}
def pos(r): return (int(r['left_encoder_count']) + int(r['right_encoder_count'])) / 2 * MM
res = []
print('trial  enc_total  hand_total  r       enc_to_trig  trig_past_edge(r)  trig_past_edge(r=1)')
for t, rr in sorted(rows.items()):
    if t not in hand:
        print(f'{t:5d}  (no hand reading, not used)'); continue
    slow = next((r for r in rr if r['state'] == 'SLOWING'), None)
    if slow is None:
        print(f'{t:5d}  (no SLOWING row, not used)'); continue
    d0, a = float(hand[t]['d0_cm']) * 10, float(hand[t]['a_cm']) * 10
    enc = pos(rr[-1]) - pos(rr[0]); trig = pos(slow) - pos(rr[0])
    r = (d0 + a) / enc
    res.append((r, trig * r - d0, trig - d0))
    print(f'{t:5d}  {enc:9.1f}  {d0 + a:10.1f}  {r:.4f}  {trig:11.1f}  {trig * r - d0:17.1f}  {trig - d0:19.1f}')
for i, (name, twin) in enumerate((('r', 1.000), ('trigger past edge, with r', None), ('trigger past edge, r=1', None))):
    v = [x[i] for x in res]
    if len(v) < 3: break
    m, sd = st.mean(v), st.stdev(v); h = T95.get(len(v), 2.0) * sd / len(v) ** 0.5
    verdict = '' if twin is None else f', twin {twin} -> ' + ('PASS' if m - h <= twin <= m + h else 'FAIL')
    print(f'{name}: mean {m:.4f}, SD {sd:.4f}, 95% CI [{m-h:.4f}, {m+h:.4f}]{verdict}')
