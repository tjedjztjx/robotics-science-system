import re, sys
from pathlib import Path

def kv(s, k):
    m = re.search(k + r'=(-?[\d.]+)', s)
    return float(m.group(1)) if m else None

for p in sys.argv[1:]:
    t = {}
    for line in Path(p).read_text(errors='replace').splitlines():
        parts = line.split(',')
        if len(parts) < 2 or not parts[1].isdigit():
            continue
        tag, n = parts[0], int(parts[1])
        if n == 0:
            continue
        d = t.setdefault(n, {})
        if tag == '#BOX_SIZE':
            d['inner'] = kv(line, 'inner_raw_mm'); d['tape'] = kv(line, 'tape_raw_mm')
        elif tag == '#PARK_STOP':
            d['park_pos'] = kv(line, 'pos_from_entry_off_mm'); d['park'] = parts[3]
        elif tag == '#ALONG_DONE':
            d['along_pos'] = kv(line, 'pos_from_entry_off_mm'); d['along_hdg'] = kv(line, 'heading_deg')
        elif tag == '#SIDE_DONE':
            d['side_pos'] = kv(line, 'pos_mm'); d['side_hdg'] = kv(line, 'heading_deg')
        elif tag == '#TURN_STOP':
            d['turn_err'] = kv(line, 'err_deg'); d['turn_tgt'] = kv(line, 'target_deg')
            d['turn_hdg'] = kv(line, 'heading_deg')
        elif tag == '#TRIAL_END':
            d['end'] = parts[2]
    print('==', p)
    print('trial,inner_mm,tape_mm,park_stop_pos,along_pos,along_hdg,side_pos,side_hdg,last_turn_tgt,last_turn_err,final_hdg_est,end')
    for n, d in sorted(t.items()):
        # final heading estimate: last turn target minus its err (err = target - heading at stop)
        fin = None
        if d.get('turn_hdg') is not None:
            fin = d['turn_hdg']
        elif d.get('turn_tgt') is not None and d.get('turn_err') is not None:
            fin = round(d['turn_tgt'] - d['turn_err'], 2)
        print(','.join(str(x) for x in [n, d.get('inner'), d.get('tape'), d.get('park_pos'), d.get('along_pos'),
              d.get('along_hdg'), d.get('side_pos'), d.get('side_hdg'), d.get('turn_tgt'), d.get('turn_err'), fin, d.get('end')]))

# final heading from encoders: last row of each trial vs first DRIVE row (firmware heading reference), deg
import csv, math
MM = 2 * math.pi * 16.0 / 358.3; B = 84.3
for p in sys.argv[1:]:
    rows = list(csv.DictReader(open(Path(p).with_name('linestop_snapshots.csv'))))
    out = []
    for n in sorted({r['trial_num'] for r in rows}, key=int):
        tr = [r for r in rows if r['trial_num'] == n]
        d0 = next((r for r in tr if r['state'] == 'DRIVING'), None)
        if not d0: continue
        e = tr[-1]
        h = ((int(e['right_encoder_count']) - int(d0['right_encoder_count'])) - (int(e['left_encoder_count']) - int(d0['left_encoder_count']))) * MM / B
        out.append(f"t{n}={math.degrees(h):.1f}")
    print('final_heading_deg', ' '.join(out))
