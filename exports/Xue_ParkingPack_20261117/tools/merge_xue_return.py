r"""Unpack Xue_Return_YYYYMMDD.zip into <dest>/<YYYYMMDD>[_n]/ without overwriting, then summarise.

Usage: python merge_xue_return.py Xue_Return_20261117.zip --dest "D:\Bristol\Robotics Science & Systems (TB-1)\XueReturns"
Summary: trials per car x box x controller, mean/SD of a and b vs targets, on_line count, dump manifests.
"""
import argparse
import csv
import re
import statistics as st
import zipfile
from pathlib import Path

TARGET_A = {9.5: 12.0, 14: 14.25, 18: 16.25}
p = argparse.ArgumentParser()
p.add_argument('zip')
p.add_argument('--dest', required=True)
a = p.parse_args()
m = re.search(r'(\d{8})', Path(a.zip).name)
base = Path(a.dest) / (m.group(1) if m else 'undated')
dest, n = base, 1
while dest.exists():
    dest = base.with_name(f'{base.name}_{n}'); n += 1
dest.mkdir(parents=True)
with zipfile.ZipFile(a.zip) as z:
    for info in z.infolist():
        target = (dest / info.filename).resolve()
        if not str(target).startswith(str(dest.resolve())):
            raise SystemExit(f'Unsafe path in zip: {info.filename}')
    z.extractall(dest)
print('Unpacked to', dest)

for man in sorted(dest.rglob('manifest.csv')):
    rows = list(csv.DictReader(man.open(encoding='utf-8')))
    bad = [r['file'] for r in rows if r.get('size_match') != 'True']
    print(f'{man.parent.relative_to(dest)}: {len(rows)} files, size mismatches: {bad or "none"}')

readings = list(dest.rglob('readings.csv'))
if not readings:
    raise SystemExit('No readings.csv found.')
groups = {}
for r in csv.DictReader(readings[0].open(encoding='utf-8-sig')):
    try:
        box = float(r['box_cm']); av = float(r['a_cm']); bv = float(r['b_cm'])
    except (ValueError, KeyError):
        continue
    key = (r['car'].strip(), box, r['controller'].strip())
    g = groups.setdefault(key, {'a': [], 'b': [], 'on': 0})
    g['a'].append(av); g['b'].append(bv); g['on'] += r.get('on_line_yes_no', '').strip().lower() == 'yes'
print('\ncar  box  controller  n  a_mean(target)  a_sd  b_mean(target)  b_sd  on_line')
for (car, box, ctl), g in sorted(groups.items()):
    sd = lambda x: st.stdev(x) if len(x) > 1 else float('nan')
    ta = TARGET_A.get(box, float("nan")); tb = box / 2
    print(f'{car:4} {box:4} {ctl:10} {len(g["a"]):2}  {st.mean(g["a"]):6.2f}({ta:5.2f})  {sd(g["a"]):5.2f}'
          f'  {st.mean(g["b"]):6.2f}({tb:5.2f})  {sd(g["b"]):5.2f}  {g["on"]}')
