r"""Summarise Xue's hand readings (readings.csv) per box: mean, SD, 95 % CI, pass/fail vs the target.

Usage:  python tools\summarize_readings.py readings.csv
Pass rule (fixed before the test, 2026-11-19): the target lies inside the 95 % CI (t) of the mean.
Rows with an empty a_cm (failed / aborted trials) are listed but not used.
"""
import csv
import statistics as st
import sys

T95 = {2: 12.706, 3: 4.303, 4: 3.182, 5: 2.776, 6: 2.571, 7: 2.447, 8: 2.365, 9: 2.306, 10: 2.262}
TARGET = {'9.5': (12.0, 4.75), '18': (16.25, 9.0)}

rows = list(csv.DictReader(open(sys.argv[1] if len(sys.argv) > 1 else 'readings.csv', encoding='utf-8-sig')))
for box, (ta, tb) in TARGET.items():
    use = [r for r in rows if r['box_cm'].strip() == box and r['a_cm'].strip()]
    skip = [r for r in rows if r['box_cm'].strip() == box and not r['a_cm'].strip()]
    print(f'== box {box} cm: {len(use)} trials used, {len(skip)} without readings')
    if len(use) < 2:
        continue
    for name, key, target in (('a', 'a_cm', ta), ('b', 'b_cm', tb)):
        v = [float(r[key]) for r in use if r[key].strip()]
        m, sd = st.mean(v), st.stdev(v)
        h = T95.get(len(v), 2.0) * sd / len(v) ** 0.5
        ok = m - h <= target <= m + h
        print(f'  {name}: mean {m:.2f} cm, SD {sd:.2f}, 95% CI [{m - h:.2f}, {m + h:.2f}], '
              f'target {target} -> {"PASS" if ok else "FAIL"} (mean - target {m - target:+.2f} cm)')
    print('  on tape:', sum(r['on_line_yes_no'].strip().lower() == 'yes' for r in use), 'of', len(use))
