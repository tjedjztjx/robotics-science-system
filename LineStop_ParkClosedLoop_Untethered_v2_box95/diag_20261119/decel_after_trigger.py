import csv,sys,re,collections,statistics as S
MM=2*3.14159265*16/358.3
def run(snap,ev,label,only=None):
    rows=collections.defaultdict(list)
    for r in csv.DictReader(open(snap)):
        try: rows[int(r['trial_num'])].append(r)
        except: pass
    line={};stop={}
    for l in open(ev):
        p=l.strip().split(',')
        if l.startswith('#LINE_DETECTED'): line[int(p[1])]=(int(p[4])+int(p[5]))/2
        if l.startswith('#PARK_STOP'): stop[int(p[1])]=(int(p[2]),float(p[-1].split('=')[1]))
    out=[]
    for k in sorted(stop):
        if only and k not in only: continue
        rr=rows[k]; t=[int(r['timestamp_ms']) for r in rr]; c=[(int(r['left_encoder_count'])+int(r['right_encoder_count']))/2 for r in rr]
        ts,trav=stop[k]; i=max(j for j in range(len(t)) if t[j]<=ts)
        v=(c[i]-c[i-3])*MM/(t[i]-t[i-3])*1000
        rest=(c[-1]-line[k])*MM; coast=rest-trav
        out.append((v,trav,coast,rest))
        print(f"{label} t{k}: v_at_stopcmd {v:.0f} mm/s  line->stopcmd {trav:.1f}  coast {coast:.1f}  line->rest {rest:.1f}  coast/v {coast/v*1000:.0f} ms")
    if len(out)>1: print(label,"MEAN v %.0f coast %.1f rest %.1f"%(S.mean(o[0] for o in out),S.mean(o[2] for o in out),S.mean(o[3] for o in out)))
import os; B=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..") + "/"
run(B+"LineStop_ParkClosedLoop_Untethered_v2/measurements/20261119_jcar_box140/s059/linestop_snapshots.csv",B+"LineStop_ParkClosedLoop_Untethered_v2/measurements/20261119_jcar_box140/s059/events.log","REAL14")
d=B+"DigitalTwin_Park/sim_measurements/20261119_162047_park_v2_trig/"
run(d+"linestop_snapshots.csv",d+"events.log","SIM",)
d=B+"LineStop_ParkClosedLoop_Untethered_v2_box95/measurements/20261119_jcar_diag95/s048/"
run(d+"linestop_snapshots.csv",d+"events.log","REAL9.5")
