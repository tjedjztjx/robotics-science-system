"""Copy the on-robot flash log to a measurements folder (LineStop_ParkAfterLine_Untethered).

Usage (robot plugged in by USB, Serial Monitor closed):
    python dump_flash.py measurements/20261117_jcar_park14 --port COM3

Sends 'D'; the robot prints every /sNNN_tTT.log file. Never erases anything.
Writes (out_dir must not exist):
    flash_dump_raw.log          everything received, verbatim
    manifest.csv                file name, size reported by the robot, bytes received, sha256
    sNNN/                       one folder per power-on session, laid out like a
                                capture_trials.py capture (serial_raw.log,
                                linestop_snapshots.csv, events.log, metadata.json,
                                non_csv_messages.log), so linestop_analysis.py works on it.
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
ROW = re.compile(r'\d+,\d+,\d+,-?\d+,-?\d+,-?\d+,-?\d+(,\d+){5},[A-Z]+')

parser = argparse.ArgumentParser()
parser.add_argument('out_dir')
parser.add_argument('--port', default='COM3')
parser.add_argument('--timeout', type=float, default=60)
args = parser.parse_args()
out = Path(args.out_dir)
if out.exists():
    raise SystemExit(f'{out} already exists; choose a new folder name.')

port = serial.Serial(port=None, baudrate=115200, timeout=0.2)
port.dtr = False
port.rts = False
port.port = args.port
port.open()
try:
    time.sleep(0.5)
    port.reset_input_buffer()
    port.write(b'D')
    data = b''
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        data += port.read(port.in_waiting or 1)
        if b'#DUMP_END' in data:  # READY lines keep arriving after the dump; stop at DUMP_END
            break
finally:
    port.close()
out.mkdir(parents=True, exist_ok=False)  # only after the port opened and data arrived
(out / 'flash_dump_raw.log').write_bytes(data)
if b'#DUMP_END' not in data:
    raise SystemExit('No complete dump received (check port, power, firmware). Raw bytes saved.')

text = data.decode('utf-8', errors='replace')
files = {}
for m in re.finditer(r'#FILE_BEGIN,(\S+?),(\d+)\r?\n(.*?)#FILE_END,\1\r?\n', text, re.S):
    files[m.group(1).lstrip('/')] = (int(m.group(2)), m.group(3))
with (out / 'manifest.csv').open('w', newline='', encoding='utf-8') as f:
    w = csv.writer(f)
    w.writerow(['file', 'size_on_robot', 'bytes_received', 'sha256', 'size_match'])
    for name, (size, body) in sorted(files.items()):
        b = body.encode('utf-8')
        w.writerow([name, size, len(b), hashlib.sha256(b).hexdigest(), size == len(b)])

sessions = {}
for name in sorted(files):
    m = re.match(r's(\d+)_t(\d+)\.log$', name)
    if m:
        sessions.setdefault(m.group(1), []).append((int(m.group(2)), name))
firmware = Path(__file__).resolve().parent
for sid, items in sorted(sessions.items()):
    case = out / f's{sid}'
    case.mkdir()
    raw = ''.join(files[name][1] for _, name in sorted(items))
    (case / 'serial_raw.log').write_text(raw, encoding='utf-8')
    rows, events, rejected, trial_status = [], [], [], {}
    for line in raw.splitlines():
        t = line.strip()
        if ROW.fullmatch(t):
            *nums, state = t.split(',')
            rows.append([int(v) for v in nums] + [state])
        elif t.startswith('#'):
            events.append(t)
            m = re.match(r'#TRIAL_END,(\d+),(\w+)', t)
            if m:
                trial_status[int(m.group(1))] = m.group(2)
        elif t and t != ','.join(FIELDS):
            rejected.append(t)
    n_complete = sum(s in ('COMPLETE', 'TIMEOUT') for s in trial_status.values())
    meta = {'source': 'on-robot flash log (untethered)', 'dumped_utc': datetime.now(timezone.utc).isoformat(),
            'port': args.port, 'session': int(sid), 'files': [n for _, n in sorted(items)],
            'trial_status': trial_status, 'complete_trials': n_complete, 'row_count': len(rows),
            'rejected_line_count': len(rejected), 'battery_voltage': 'not measured',
            'timestamp_semantics': 'encoder-read completion time; approximate snapshot time',
            'firmware_sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                                for p in firmware.iterdir() if p.suffix in ('.ino', '.h', '.cpp')}}
    (case / 'metadata.json').write_text(json.dumps(meta, indent=2), encoding='utf-8')
    (case / 'events.log').write_text('\n'.join(events) + '\n', encoding='utf-8')
    (case / 'non_csv_messages.log').write_text('\n'.join(rejected), encoding='utf-8')
    with (case / 'linestop_snapshots.csv').open('x', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(FIELDS)
        w.writerows(rows)
    print(json.dumps({'session': case.name, 'complete_trials': n_complete, 'rows': len(rows),
                      'trial_status': trial_status}), flush=True)
print('Saved to', out)
