"""Summary statistics of 2026-11-21 hand readings (both cars) for the group report.
Inputs are copied verbatim from handreadings_20261121.csv (J car, blocks A/C/E) and
XueReturn*/readings_Xue_*.csv (X car, blocks B/D). Exclusions are those written in the
reading files before analysis: B10 a (14.3, logged stop identical to others),
C5 b (10.0, encoder side stop on target), C4 (fell off table, no reading)."""
import numpy as np
from math import sqrt
TARGET = {14: (14.30, 7.05), 18: (16.48, 9.23)}
INNER_MM = {14: 141.0, 18: 184.6}
CAR_D_MM = 95.0
# (block, car, box, a, b)   None = excluded / missing
R = []
def add(block, car, box, ab):
    for a, b in ab: R.append((block, car, box, a, b))
add('A','J',14,[(14.7,7.1),(14.6,7.6),(14.5,7.4),(14.4,7.5),(14.8,7.6)])
add('A','J',18,[(16.7,9.8),(15.9,9.5),(16.5,9.6),(15.9,9.7),(16.7,9.6)])
add('C','J',14,[(14.2,5.5),(14.0,7.8),(14.0,7.4),(14.3,None),(13.9,7.5)])
add('C','J',18,[(15.7,10.2),(15.5,9.7),(15.8,10.3),(15.7,10.1),(16.1,10.1)])
add('E','J',14,[(14.5,7.1),(14.2,7.4),(13.9,7.3),(13.9,7.5),(14.3,6.9)])
add('E','J',18,[(16.1,10.3),(16.3,9.2),(15.6,10.0)])
add('B','X',14,[(14.6,6.3),(15.0,6.6),(14.5,6.2),(14.7,6.3),(14.6,6.3)])
add('B','X',18,[(17.2,8.6),(16.6,8.7),(16.6,8.7),(16.7,8.8),(None,8.6)])
add('D','X',14,[(15.0,6.0),(14.5,5.0),(14.8,6.5)])
add('D','X',18,[(17.2,8.2),(17.0,8.3),(17.2,8.3)])
TWIN = {('sq',14):(14.28,7.53), ('sq',18):(16.27,9.69),   # twin v1, square start (fit check)
        ('arb',14):(14.4,7.5), ('arb',18):(16.3,9.7)}     # twin v1 3b, locked for 11-26
def tci(x):
    x = np.array([v for v in x if v is not None]); n = len(x)
    t = {2:12.71,3:4.303,4:3.182,5:2.776,6:2.571}[n] if n<7 else 2.45
    return n, x.mean(), x.std(ddof=1), t*x.std(ddof=1)/sqrt(n)
if __name__ == '__main__':
    print('block car box | n  a_mean+-CI  (a-tgt) a_SD | b_mean+-CI (b-tgt) b_SD | b_RMS_err')
    for blk in 'ABCDE':
        for box in (14,18):
            rows = [r for r in R if r[0]==blk and r[2]==box]
            if not rows: continue
            ta, tb = TARGET[box]
            na, ma, sa, ca = tci([r[3] for r in rows]); nb, mb, sb, cb = tci([r[4] for r in rows])
            be = np.array([r[4]-tb for r in rows if r[4] is not None])
            print(f'{blk} {rows[0][1]} {box} | {na} {ma:.2f}+-{ca:.2f} ({ma-ta:+.2f}) {sa:.2f} | {nb} {mb:.2f}+-{cb:.2f} ({mb-tb:+.2f}) {sb:.2f} | {sqrt((be**2).mean()):.2f}')
    for box in (14,18):
        print(box, 'inside margin each way (cm):', (INNER_MM[box]-CAR_D_MM)/20)
