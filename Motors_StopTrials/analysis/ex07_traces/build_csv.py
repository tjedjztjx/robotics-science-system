"""Convert J's stop-test logs into the Motor Exercise 07 CSV format.
One trial_id per (batch, trial, wheel). The 'step' is the stop request:
first row with zero requested PWM after the drive phase."""
import sys, pandas as pd, numpy as np
from pathlib import Path
ROOT = Path(sys.argv[1]); OUT = Path(sys.argv[2])
PRE_MS, POST_MS, TRANS_MS = 400, 700, 450   # window and transient length
batches = [
  # folder, csv, condition, split
  ("Motors_StopTrials/measurements/20261021_pwm080", "motor_exercise02_encoder_snapshots.csv", "air", "fit"),
  ("Motors_StopTrials/measurements/20261021_pwm160", "motor_exercise02_encoder_snapshots.csv", "air", "fit"),
  ("Motors_StopTrials/measurements/20261021_pwm120", "motor_exercise02_encoder_snapshots.csv", "air", "held back"),
  ("Motors_StopTrials/measurements/20261022_pwm060_b", "motor_exercise02_encoder_snapshots.csv", "air", "held back"),
  ("Motors_StopTrials/measurements/20261022_pwm200_b", "motor_exercise02_encoder_snapshots.csv", "air", "held back"),
  ("Motors_StopTrials/measurements/20261022_pwm120_rev", "motor_exercise02_encoder_snapshots.csv", "air", "held back"),
  ("LineStop/measurements/20261105_line_pwm080_batch02", "linestop_snapshots.csv", "floor", "held back (floor)"),
  ("LineStop/measurements/20261105_line_pwm120", "linestop_snapshots.csv", "floor", "held back (floor)"),
  ("LineStop/measurements/20261105_line_pwm160", "linestop_snapshots.csv", "floor", "held back (floor)"),
]
rows = []; log = []
for folder, csv, cond, split in batches:
    d = pd.read_csv(ROOT / folder / csv)
    for tn, t in d.groupby("trial_num"):
        t = t.sort_values("sample_num").reset_index(drop=True)
        if folder.endswith("20261021_pwm080") and tn == 1:
            log.append(f"skip {folder} t1: ABORTED per metadata"); continue
        if "state" in t and not (t["state"] == "STOPPING").any():
            log.append(f"skip {folder} t{tn}: no STOPPING"); continue
        drive = t.index[t.requested_left_pwm != 0]
        if len(drive) < 20: log.append(f"skip {folder} t{tn}: short drive"); continue
        stop_i = drive[-1] + 1
        if stop_i >= len(t) or t.timestamp_ms.iloc[-1] - t.timestamp_ms.iloc[stop_i] < POST_MS:
            log.append(f"skip {folder} t{tn}: incomplete after stop"); continue
        pwm = int(t.requested_left_pwm.iloc[drive[-1]])
        ts = int(t.timestamp_ms.iloc[stop_i])
        # LineStop drive is short: keep only drive rows at least 200 ms after drive start
        drive_start_ts = t.timestamp_ms.iloc[drive[0]]
        pre = min(PRE_MS, ts - drive_start_ts - 300) if cond == "floor" else PRE_MS
        w = t[(t.timestamp_ms >= ts - pre) & (t.timestamp_ms <= ts + POST_MS)]
        tag = folder.split("/")[-1].replace("_snapshots", "")
        for wheel in ["left", "right"]:
            tid = f"{cond}_{tag}_t{tn}_{wheel}"
            for k, r in enumerate(w.itertuples()):
                el = r.timestamp_ms - ts
                phase = "initial_hold" if el < 0 else ("transient" if el <= TRANS_MS else "final_hold")
                rows.append(dict(trial_id=tid, split=split, wheel=wheel,
                    direction="reverse" if pwm < 0 else "forward", sample_num=k,
                    timestamp_ms=int(r.timestamp_ms), step_timestamp_ms=ts,
                    PWM=int(getattr(r, f"requested_{wheel}_pwm")),
                    encoder_count=int(getattr(r, f"{wheel}_encoder_count")), phase=phase,
                    condition=cond, batch=tag, drive_pwm=pwm, source_trial=int(tn)))
        log.append(f"ok {tag} t{tn} pwm={pwm} pre={pre}ms")
df = pd.DataFrame(rows)
df.to_csv(OUT, index=False)
print("\n".join(log)); print(df.groupby(["condition","split","batch"]).trial_id.nunique())
