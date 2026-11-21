"""Record CALIBRATE_MODE readings for one labelled surface position.

Listens only (motors stay off in CALIBRATE_MODE). Appends the raw #CAL lines,
tagged with --label, to OUT_FILE and prints min / mean / max for DN1..DN5:

    python capture_calibration.py measurements\\20261028_calibration\\calibration_readings.txt --label white_1 --seconds 5
"""
import argparse
import statistics
import time
from datetime import datetime, timezone
from pathlib import Path

import serial

parser = argparse.ArgumentParser()
parser.add_argument('out_file')
parser.add_argument('--label', required=True)
parser.add_argument('--port', default='COM3')
parser.add_argument('--seconds', type=float, default=5)
args = parser.parse_args()
out = Path(args.out_file)
out.parent.mkdir(parents=True, exist_ok=True)
readings = []
port = serial.Serial(port=None, baudrate=115200, timeout=0.2)
port.dtr = False
port.rts = False
port.port = args.port
port.open()
try:
    pending = b''
    deadline = time.monotonic() + args.seconds
    with out.open('a', encoding='utf-8') as f:
        f.write(f'#LABEL,{args.label},{datetime.now(timezone.utc).isoformat()}\n')
        while time.monotonic() < deadline:
            pending += port.read(port.in_waiting or 1)
            while b'\n' in pending:
                line, pending = pending.split(b'\n', 1)
                text = line.decode('utf-8', errors='replace').strip()
                if not text.startswith('#CAL,'):
                    continue
                f.write(f'{args.label},{text}\n')
                readings.append([int(v) for v in text.split(',')[2:7]])
finally:
    port.close()
print(f'{args.label}: {len(readings)} readings')
if readings:
    for i in range(5):
        col = [r[i] for r in readings]
        print(f'  DN{i + 1}: min {min(col):5d}  mean {statistics.mean(col):7.1f}  max {max(col):5d}')
