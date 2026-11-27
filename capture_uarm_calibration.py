#!/usr/bin/env python3
"""Capture U-Arm raw readings for calibration; does not connect to FR3."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import re
import statistics
import time

import serial


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('output', help='new JSON output file, existing files are not overwritten')
    p.add_argument('--port', default='/dev/ttyUSB0')
    p.add_argument('--count', type=int, default=20)
    args = p.parse_args()
    if not 3 <= args.count <= 200:
        p.error('count must be between 3 and 200')
    out = Path(args.output)
    if out.exists():
        p.error('output already exists')
    rows = []
    with serial.Serial(args.port, 115200, timeout=.12, write_timeout=.12) as port:
        for _ in range(args.count):
            sample = []
            for i in range(8):
                port.reset_input_buffer()
                port.write(f'#{i:03d}PRAD!'.encode('ascii'))
                response = port.read_until(b'!').decode('ascii', errors='replace')
                match = re.search(rf'#{i:03d}P(\d{{4}})!', response)
                if match is None:
                    raise RuntimeError(f'ID {i}: missing or invalid response {response!r}')
                sample.append(int(match.group(1)))
            rows.append(sample)
    medians = [statistics.median(row[i] for row in rows) for i in range(8)]
    spreads = [max(row[i] for row in rows) - min(row[i] for row in rows) for i in range(8)]
    result = {'time': datetime.now().astimezone().isoformat(), 'port': args.port,
              'count': len(rows), 'median': medians, 'peak_to_peak': spreads, 'samples': rows,
              'notice': 'Raw readings only; this does not certify physical angle or safe motion.'}
    with out.open('x', encoding='utf-8') as f:
        json.dump(result, f, ensure_ascii=False, indent=2)
    print('median:', medians)
    print('peak-to-peak:', spreads)
    print('saved:', out)


if __name__ == '__main__':
    main()
