"""Reverse-brake vs zero-PWM stop, J's car, floor, PWM 120 (LineStop_BrakeLong, 2026-11-12).

For each trial: speed before the line (last 200 ms), wheel speed in 50 ms bins after the stop/brake
command, and travel after the command (peak = furthest forward point; final = at rest).
Usage: python brake_compare.py <measurements/20261112_jcar_brakelong> [--out brake_compare.csv]
"""
import argparse, csv, math, os, re, statistics as st

MM = 2 * math.pi * 16 / 358.3  # mm per encoder count (r = 16 mm, 358.3 counts/rev)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder')
    ap.add_argument('--out', default='brake_compare.csv')
    a = ap.parse_args()
    ev = open(os.path.join(a.folder, 'events.log')).read()
    stop = {int(m.group(1)): (int(m.group(2)), int(m.group(3)))
            for m in re.finditer(r'#LINE_DETECTED,(\d+),(\d+),.*brake_ms=(\d+)', ev)}
    rows = list(csv.DictReader(open(os.path.join(a.folder, 'linestop_snapshots.csv'))))
    out, by = [], {}
    for t, (ts, brake) in sorted(stop.items()):
        r = [x for x in rows if int(x['trial_num']) == t]
        T = [int(x['timestamp_ms']) - ts for x in r]
        E = {'L': [int(x['left_encoder_count']) for x in r], 'R': [int(x['right_encoder_count']) for x in r]}
        i0 = max(i for i in range(len(T)) if T[i] <= 0)
        j = min(i for i in range(len(T)) if T[i] >= -200)
        def idx(ms): return min(i for i in range(len(T)) if T[i] >= ms)
        for w in 'LR':
            e = E[w]
            v0 = (e[i0] - e[j]) / (T[i0] - T[j]) * 1000 * MM
            bins = [(e[idx(b + 50)] - e[idx(b)]) / (T[idx(b + 50)] - T[idx(b)]) * 1000 * MM for b in range(0, 400, 50)]
            peak = (max(e[i0:]) - e[i0]) * MM
            final = (e[-1] - e[i0]) * MM
            out.append([t, brake, w, round(v0, 1), round(peak, 2), round(final, 2)] + [round(b, 1) for b in bins])
            by.setdefault((brake, w), []).append((peak, final, bins))
    with open(a.out, 'w', newline='') as f:
        wr = csv.writer(f)
        wr.writerow(['trial', 'brake_ms', 'wheel', 'v0_mm_s', 'travel_peak_mm', 'travel_final_mm'] +
                    [f'v_{b}_{b+50}ms' for b in range(0, 400, 50)])
        wr.writerows(out)
    print('brake_ms wheel n  peak travel mm (mean, SD)  final mm  | mean speed 0-200 ms minus brake-0 (mm/s)')
    for (brake, w), v in sorted(by.items()):
        pk = [x[0] for x in v]; fn = [x[1] for x in v]
        ref = by[(0, w)]
        d = [st.mean(x[2][k] for x in v) - st.mean(x[2][k] for x in ref) for k in range(4)]
        print(f'{brake:8d} {w}  {len(v)}  {st.mean(pk):6.1f} {st.stdev(pk):4.1f}   {st.mean(fn):6.1f}  | ' +
              ' '.join(f'{x:+5.1f}' for x in d))

if __name__ == '__main__':
    main()
