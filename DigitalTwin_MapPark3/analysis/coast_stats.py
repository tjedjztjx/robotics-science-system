"""Coast after every stop command, from linestop_snapshots.csv (robot or twin, same format).

For each row where the requested PWM goes from non-zero (both wheels) to 0/0, classify the motion just before:
  fwd  (both wheels forward), rev (both backward), turn (opposite signs),
and report the speed just before (mm/ms or deg/ms from the last 30 ms of encoder change) and the travel after the
stop command until the wheels are still (mean wheel travel in mm, or encoder heading change in deg).
Usage: python coast_stats.py <snapshots.csv> [more.csv ...] [--b-eff 84.3] [--out coast.csv]
Note: MapPark3 logs settle/stop rows only every 4th sample; the end of a coast is still exact (wheels at rest).
"""
import argparse, csv, math, sys, collections

MM = 2 * math.pi * 16 / 358.3

FIELDS = ['trial_num', 'sample_num', 'timestamp_ms', 'requested_left_pwm', 'requested_right_pwm', 'left_encoder_count',
          'right_encoder_count', 'dn1', 'dn2', 'dn3', 'dn4', 'dn5', 'state']

def runs(path):
    """Rows of linestop_snapshots.csv PLUS data rows that dump_flash.py put into non_csv_messages.log: its row regex
    ends in [A-Z]+, so states with a digit (ASETTLE2, TURN1, SETTLE3, ...) were filed as 'non-CSV'. Nothing was lost."""
    import os
    recs = []
    with open(path, newline='') as f:
        recs += list(csv.DictReader(f))
    extra = os.path.join(os.path.dirname(path), 'non_csv_messages.log')
    if os.path.exists(extra):
        for line in open(extra):
            p = line.strip().split(',')
            if len(p) == 13 and p[0].isdigit():
                recs.append(dict(zip(FIELDS, p)))
    rows = collections.defaultdict(list)
    for r in recs:
        try:
            rows[int(r['trial_num'])].append((int(r['sample_num']), int(r['timestamp_ms']), float(r['requested_left_pwm']),
                float(r['requested_right_pwm']), int(r['left_encoder_count']), int(r['right_encoder_count']), r['state']))
        except (ValueError, KeyError, TypeError):
            pass
    return {k: [x[1:] for x in sorted(v)] for k, v in rows.items()}

def stops(rows, b_eff):
    out = []
    for i in range(1, len(rows)):
        t, pl, pr, l, r, st = rows[i]
        t0, pl0, pr0, l0, r0, st0 = rows[i - 1]
        if not (pl == 0 and pr == 0 and pl0 != 0 and pr0 != 0):
            continue
        kind = 'fwd' if pl0 > 0 and pr0 > 0 else 'rev' if pl0 < 0 and pr0 < 0 else 'turn'
        # The stop command was issued after the previous row was read: take that row as the reference.
        j = i - 1
        k = j
        while k > 0 and rows[j][0] - rows[k][0] < 30:
            k -= 1
        dt = rows[j][0] - rows[k][0]
        # rest = first later row after which the counts do not change for >= 150 ms
        m = i
        while m < len(rows) - 1:
            n = m
            while n < len(rows) - 1 and rows[n][3] == rows[m][3] and rows[n][4] == rows[m][4]:
                n += 1
            if rows[n][0] - rows[m][0] >= 150 or n == len(rows) - 1:
                break
            m = n
        rest = rows[m]
        if kind == 'turn':
            h = lambda row: (row[4] - row[3]) * MM / b_eff * 180 / math.pi
            v = (h(rows[j]) - h(rows[k])) / dt if dt else 0
            coast = h(rest) - h(rows[j])
            unit = 'deg'
        else:
            s = lambda row: 0.5 * (row[3] + row[4]) * MM
            v = (s(rows[j]) - s(rows[k])) / dt if dt else 0
            coast = s(rest) - s(rows[j])
            unit = 'mm'
        out.append(dict(kind=kind, state=st0, pwm_l=pl0, pwm_r=pr0, speed_per_ms=round(v, 4), coast=round(coast, 2),
                        unit=unit, coast_ms=rest[0] - rows[j][0], t_cmd=rows[j][0]))
    return out

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', nargs='+')
    ap.add_argument('--b-eff', type=float, default=84.3)
    ap.add_argument('--out')
    a = ap.parse_args()
    allr = []
    for p in a.csv:
        for trial, rows in sorted(runs(p).items()):
            for s in stops(rows, a.b_eff):
                s.update(file=p, trial=trial)
                allr.append(s)
    w = csv.DictWriter(open(a.out, 'w', newline='') if a.out else sys.stdout,
                       fieldnames=['file', 'trial', 'state', 'kind', 'pwm_l', 'pwm_r', 'speed_per_ms', 'coast', 'unit', 'coast_ms', 't_cmd'])
    w.writeheader(); w.writerows(allr)
    by = collections.defaultdict(list)
    for s in allr:
        by[(s['state'], s['kind'])].append(s)
    print('\nsummary (state before stop, kind): n, mean speed, mean coast, sd coast', file=sys.stderr)
    for k, v in sorted(by.items()):
        c = [x['coast'] for x in v]; sp = [x['speed_per_ms'] for x in v]
        mu = sum(c) / len(c); sd = (sum((x - mu) ** 2 for x in c) / (len(c) - 1)) ** .5 if len(c) > 1 else 0
        print(f'  {k[0]:10s} {k[1]:4s} n={len(v):2d} v={sum(sp)/len(sp):.4f} coast={mu:6.2f} sd={sd:4.2f} {v[0]["unit"]}', file=sys.stderr)
