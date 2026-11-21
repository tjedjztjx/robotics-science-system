r"""Box size per run from the dumped flash log (raw serial log of a session) + optional hand L per box.
Usage: python analyse_boxsize.py <dump folder> [<dump folder> ...]
Prints every #BOX_SIZE line with its session/trial; pair them with the hand notes in the README of each block.
"""
import re, sys
from pathlib import Path
for d in sys.argv[1:]:
    for f in sorted(Path(d).glob('s*/serial_raw.log')):
        for line in open(f, encoding='utf-8', errors='replace'):
            if line.startswith(('#BOX_SIZE', '#TAPE_TIMEOUT', '#INSIDE_TIMEOUT', '#LINE_TIMEOUT')):
                print(f.parent.name, line.strip())
