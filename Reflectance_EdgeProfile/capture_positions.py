"""Save the serial stream from Reflectance_EdgeProfile until every planned record is done.

Listens only. Writes serial_raw.log, profile_samples.csv and plan.csv (record number to
planned position). The nth button press is the nth row of the plan.

    python capture_positions.py measurements/YYYYMMDD_edge_profile --port COM4
"""
import argparse
import csv
import re
import time
from pathlib import Path

import serial

FIT = list(range(190, 216, 2))     # bumper seam from paper seam, mm
CHECK = [197, 205]                 # never used to draw the profile

ap = argparse.ArgumentParser()
ap.add_argument("out_dir")
ap.add_argument("--port", default="COM4")
ap.add_argument("--seconds", type=float, default=2400)
ap.add_argument("--rounds", type=int, nargs="+", default=[1, 2, 3], help="round numbers to run; even rounds go downwards")
ap.add_argument("--no-start-controls", action="store_true")
ap.add_argument("--black-only", action="store_true", help="plan is one black control record")
a = ap.parse_args()
plan = [] if a.no_start_controls else [("white_control", ""), ("black_control", "")]
for r in a.rounds:
    order = FIT if r % 2 == 1 else FIT[::-1]
    plan += [("fit", p) for p in order] + [("check", p) for p in CHECK]
plan += [("white_control", ""), ("black_control", "")]
if a.black_only:
    plan = [("black_control", "")]
out = Path(a.out_dir)
out.mkdir(parents=True, exist_ok=False)
with (out / "plan.csv").open("w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["record_num", "kind", "planned_position_mm"])
    w.writerows([i + 1, k, p] for i, (k, p) in enumerate(plan))
port = serial.Serial(port=None, baudrate=115200, timeout=0.2)
port.dtr = False
port.rts = False
port.port = a.port
port.open()
rows, done = [], 0
deadline = time.monotonic() + a.seconds
try:
    with (out / "serial_raw.log").open("xb") as raw:
        pending = b""
        while time.monotonic() < deadline and done < len(plan):
            chunk = port.read(port.in_waiting or 1)
            if not chunk:
                continue
            raw.write(chunk)
            raw.flush()
            pending += chunk
            while b"\n" in pending:
                line, pending = pending.split(b"\n", 1)
                text = line.decode("utf-8", errors="replace").strip()
                if re.fullmatch(r"\d+(,\d+){7}", text):
                    rows.append([int(v) for v in text.split(",")])
                elif text.startswith("#REC_END"):
                    done += 1
                    print(text, flush=True)
                elif text.startswith(("#FAULT", "#CONFIG")):
                    print(text, flush=True)
finally:
    port.close()
    with (out / "profile_samples.csv").open("x", newline="") as f:
        w = csv.writer(f)
        w.writerow(["record_num", "sample_num", "timestamp_ms", "dn1", "dn2", "dn3", "dn4", "dn5"])
        w.writerows(rows)
    print(f"records done {done} of {len(plan)}", flush=True)
