r"""Print the key log lines of each LineStop_MapPark3 run (align + MapPark2): box size, plan, along stop, turns, side drive, side stop.
Usage: python analyse_mappark3.py <dump folder>
"""
import re, sys
from pathlib import Path
KEYS = ('#EDGE_ANGLE', '#BACK_STOP', '#ALIGN_CHECK', '#ALIGN_DONE', '#ALIGN_FAIL', '#MAPPARK2_START', '#BOX_SIZE', '#PARK_PLAN', '#PARK_STOP', '#ALONG_DONE', '#TURN_STOP', '#SIDE_START', '#SIDE_ON',
        '#SIDE_STOP', '#SIDE_REV_SKIPPED', '#SIDE_DONE', '#TRIAL_END', 'TIMEOUT')
for f in sorted(Path(sys.argv[1]).glob('s*/serial_raw.log')):
    for line in open(f, encoding='utf-8', errors='replace'):
        if line.startswith(KEYS) or 'TIMEOUT' in line and line.startswith('#'):
            print(f.parent.name, line.strip())
