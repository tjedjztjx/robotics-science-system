"""Capture a batch of button-started stop trials. Never sends a start command.

Adapted from motors_pilot/capture_serial.py: same output files, but keeps
listening until --trials COMPLETE trials (or --seconds, or Ctrl+C), and
hashes the LineStop firmware. LineStop rows have 13 columns (7 motor
columns, DN1..DN5, state); trials end COMPLETE or TIMEOUT.
"""
import argparse
import csv
import hashlib
import json
import re
import time
from datetime import datetime, timezone
from pathlib import Path

import serial

FIELDS = ['trial_num', 'sample_num', 'timestamp_ms', 'requested_left_pwm',
          'requested_right_pwm', 'left_encoder_count', 'right_encoder_count',
          'dn1', 'dn2', 'dn3', 'dn4', 'dn5', 'state']
parser = argparse.ArgumentParser()
parser.add_argument('out_dir')
parser.add_argument('--port', default='COM3')
parser.add_argument('--trials', type=int, default=5)
parser.add_argument('--seconds', type=float, default=1800)
args = parser.parse_args()
firmware = Path(__file__).resolve().parent
case = Path(args.out_dir)
case.mkdir(parents=True, exist_ok=False)
rows, events, rejected = [], [], []
trial_status = {}
status = 'NO_COMPLETE_TRIAL'
metadata = {'capture_started_utc': datetime.now(timezone.utc).isoformat(),
            'port': args.port, 'baud': 115200, 'target_complete_trials': args.trials,
            'physical_setup': 'Floor line-stop trial; record surface, line and start distance in notes',
            'battery_voltage': 'not measured',
            'timestamp_semantics': 'encoder-read completion time; approximate snapshot time'}
metadata['firmware_sha256'] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                               for p in firmware.iterdir() if p.suffix in ('.ino', '.h', '.cpp')}
port = serial.Serial(port=None, baudrate=115200, timeout=0.2)
port.dtr = False
port.rts = False
port.port = args.port
print('Capture directory:', case, flush=True)
try:
    port.open()
    print('Listening only; motors start only after your physical button press.', flush=True)
    deadline = time.monotonic() + args.seconds
    with (case / 'serial_raw.log').open('xb') as raw:
        pending = b''
        while time.monotonic() < deadline:
            chunk = port.read(port.in_waiting or 1)
            if not chunk:
                continue
            raw.write(chunk)
            raw.flush()
            pending += chunk
            while b'\n' in pending:
                line, pending = pending.split(b'\n', 1)
                text = line.decode('utf-8', errors='replace').strip()
                if re.fullmatch(r'\d+,\d+,\d+,-?\d+,-?\d+,-?\d+,-?\d+(,\d+){5},[A-Z]+', text):
                    *nums, state = text.split(',')
                    rows.append([int(v) for v in nums] + [state])
                elif text.startswith('#'):
                    events.append(text)
                    if text.startswith('#FAULT') and 'TEAMNAME_NOT_ACKNOWLEDGED' in text:
                        if sum('TEAMNAME_NOT_ACKNOWLEDGED' in e for e in events) == 1:
                            print(text, flush=True)
                    elif any(text.startswith(s) for s in ('#TEAM', '#CONFIG', '#TRIAL_CONFIG', '#TRIAL_BEGIN', '#LINE_',
                                                          '#FAULT', '#TRIAL_END', '#READY', '#WARNING', '#REFUSED')):
                        print(text, flush=True)
                    m = re.match(r'#TRIAL_END,(\d+),(\w+)', text)
                    if m:
                        trial_status[int(m.group(1))] = m.group(2)
                        if sum(s in ('COMPLETE', 'TIMEOUT') for s in trial_status.values()) >= args.trials:
                            deadline = 0
                elif text and text != ','.join(FIELDS):
                    rejected.append(text)
            if deadline == 0:
                break
except KeyboardInterrupt:
    status = 'CAPTURE_INTERRUPTED'
except Exception as exc:
    status = 'CAPTURE_ERROR'
    metadata['error'] = repr(exc)
finally:
    if port.is_open:
        port.close()
    n_complete = sum(s in ('COMPLETE', 'TIMEOUT') for s in trial_status.values())
    if status == 'NO_COMPLETE_TRIAL' and n_complete:
        status = 'COMPLETE' if n_complete >= args.trials else 'PARTIAL'
    metadata.update(status=status, trial_status=trial_status, complete_trials=n_complete,
                    row_count=len(rows), rejected_line_count=len(rejected),
                    capture_ended_utc=datetime.now(timezone.utc).isoformat())
    (case / 'metadata.json').write_text(json.dumps(metadata, indent=2), encoding='utf-8')
    (case / 'events.log').write_text('\n'.join(events) + '\n', encoding='utf-8')
    (case / 'non_csv_messages.log').write_text('\n'.join(rejected), encoding='utf-8')
    with (case / 'linestop_snapshots.csv').open('x', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(FIELDS)
        writer.writerows(rows)
    print(json.dumps({'directory': str(case), 'status': status,
                      'complete_trials': n_complete, 'rows': len(rows)}), flush=True)
