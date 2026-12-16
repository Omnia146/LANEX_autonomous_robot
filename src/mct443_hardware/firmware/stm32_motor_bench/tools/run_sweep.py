#!/usr/bin/env python3
"""Run the on-board duty sweep over the Nucleo's virtual COM port and save it as CSV.

    pip install pyserial
    python3 tools/run_sweep.py --port /dev/ttyACM0 --out sweep.csv            # Linux
    python3 tools/run_sweep.py --port COM5 --out sweep.csv --step 1           # Windows

The firmware prints one "W,pass,duty_pct,rpm,counts,window_s" line per point. This script
writes them (without the "W," prefix) plus the sweep settings as comment lines.
Ctrl+C sends a key to the board, which aborts the sweep and stops the motor.
"""
import argparse
import sys
import time

import serial


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--out", default="sweep.csv")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--step", type=int, default=2, help="duty step in %% (default 2)")
    ap.add_argument("--settle", type=int, default=800, help="settle time per point, ms")
    ap.add_argument("--measure", type=int, default=700, help="measuring window per point, ms")
    ap.add_argument("--max-duty", type=float, default=57.1,
                    help="MAX_DUTY_PCT from config.h, only used for the time estimate")
    a = ap.parse_args()

    points = 2 * (2 * int(a.max_duty // a.step) + 1)
    eta = points * (a.settle + a.measure) / 1000
    print(f"sweep: {points} points, about {eta / 60:.1f} min. Ctrl+C aborts and stops the motor.")

    with serial.Serial(a.port, a.baud, timeout=0.5) as ser, open(a.out, "w", newline="") as f:
        ser.reset_input_buffer()
        ser.write(b"s\n")
        time.sleep(0.2)
        ser.reset_input_buffer()
        ser.write(f"sweep {a.step} {a.settle} {a.measure}\n".encode())
        f.write("pass,duty_pct,rpm,counts,window_s\n")
        try:
            deadline = time.time() + eta * 1.5 + 30
            while time.time() < deadline:
                line = ser.readline().decode(errors="replace").strip()
                if not line:
                    continue
                if line.startswith("W,"):
                    f.write(line[2:] + "\n")
                    f.flush()
                    print(line[2:])
                elif line.startswith("#"):
                    print(line)
                    if line.startswith("# sweep "):
                        f.write(line + "\n")
                    if line.startswith("# done") or line.startswith("# aborted") or "E-STOP" in line:
                        break
            else:
                print("timed out waiting for the sweep to finish", file=sys.stderr)
                ser.write(b"s\n")
                return 1
        except KeyboardInterrupt:
            ser.write(b"s\n")
            print("\naborted, motor stopped")
            return 1
    print(f"saved {a.out}. Plot it: python3 tools/plot_duty_speed.py {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
