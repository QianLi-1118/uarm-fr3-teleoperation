#!/usr/bin/env python3
"""Query raw Zhonglin servo positions without initialization or calibration."""
import argparse
import re
import time

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="serial device, e.g. /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--ids", type=int, nargs="+", default=list(range(7)))
    parser.add_argument("--watch", action="store_true", help="repeat until Ctrl+C")
    parser.add_argument("--interval", type=float, default=0.5, help="seconds between samples")
    args = parser.parse_args()
    if any(not 0 <= servo_id <= 999 for servo_id in args.ids):
        parser.error("IDs must be between 0 and 999")
    if args.interval < 0:
        parser.error("interval must be nonnegative")
    with serial.Serial(args.port, args.baud, timeout=0.12, write_timeout=0.12) as port:
        while True:
            for servo_id in args.ids:
                port.reset_input_buffer()
                port.write(f"#{servo_id:03d}PRAD!".encode("ascii"))
                time.sleep(0.05)
                response = port.read(port.in_waiting or 1).decode("ascii", errors="replace")
                match = re.search(rf"#{servo_id:03d}P(\d{{4}})", response)
                if match:
                    print(f"ID {servo_id}: raw={match.group(1)} response={response!r}", flush=True)
                else:
                    print(f"ID {servo_id}: no valid response; received={response!r}", flush=True)
            if not args.watch:
                break
            time.sleep(args.interval)


if __name__ == "__main__":
    main()
