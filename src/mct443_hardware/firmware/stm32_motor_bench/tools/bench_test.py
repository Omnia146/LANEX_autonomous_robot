#!/usr/bin/env python3
"""Guided bench test: runs every acceptance check over the serial port and prints PASS/FAIL.

    pip install pyserial matplotlib
    python3 tools/bench_test.py --port /dev/ttyACM0          # Linux   (COM5 on Windows)
    python3 tools/bench_test.py --port COM5 --method count   # no tachometer: count turns by eye

Steps (each one tells you what to do and waits for Enter):
  1. Reset       press RESET, the motor must stay still, the firmware must boot with duty 0
  2. E-stop      motor runs, you press the blue B1 button, it must stop
  3. Direction   + and - duty must turn the motor both ways with matching encoder sign
  4. Gear ratio  turn the output shaft 10 turns by hand, the firmware must count 10.00 turns
  5. Speed       firmware rpm vs your tachometer (or a counted number of turns): error < 5 %
  6. Sweep       duty vs speed in both directions, saved as CSV + PNG with the dead zone

Results go to bench_results/<date_time>/: report.md, sweep.csv, duty_vs_speed.png, serial.log.
Ctrl+C at any point stops the motor. Skip steps with --skip reset,estop,... .
"""
import argparse
import datetime as dt
import os
import re
import subprocess
import sys
import time
from pathlib import Path

import serial

STEPS = ["reset", "estop", "direction", "gear", "speed", "sweep"]
SPEED_TOL = 5.0     # % allowed between firmware and reference speed
TIME_SCALE = float(os.environ.get("BENCH_TIME_SCALE", "1"))  # >1 only for slow emulator dry runs
GEAR_TOL = 1.0      # % allowed on the 10-turn hand count (keeps most of the 5 % budget for the speed test)


class Bench:
    def __init__(self, port, baud, log_path):
        self.ser = serial.serial_for_url(port, baudrate=baud, timeout=0.2)
        self.log = open(log_path, "w")
        self.info = {}

    def _log(self, direction, text):
        self.log.write(f"{time.monotonic():10.3f} {direction} {text}\n")
        self.log.flush()

    def send(self, cmd):
        self._log(">", cmd)
        self.ser.write((cmd + "\n").encode())

    def lines(self, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode(errors="replace").strip()
            if line:
                self._log("<", line)
                yield line

    def wait_for(self, pattern, timeout):
        rx = re.compile(pattern)
        for line in self.lines(timeout):
            m = rx.search(line)
            if m:
                return line, m
        return None, None

    def drain(self, t=0.3):
        for _ in self.lines(t):
            pass

    def stop(self):
        try:
            self.send("s")
        except Exception:
            pass

    def query_info(self):
        self.drain()
        self.send("i")
        line, _ = self.wait_for(r"^# duty=", 2)
        if not line:
            raise RuntimeError("no answer to 'i': wrong port, or the firmware is not running")
        for key, val in re.findall(r"(\w+)=([-\w.%]+)", line):
            self.info[key] = val.rstrip("%")
        return line

    def duty(self, pct):
        self.send(f"d {pct:g}")
        self.wait_for(r"^# duty=", 2)

    def measure(self, ms):
        self.send(f"m {ms}")
        line, m = self.wait_for(r"^M,([-\d.]+),([-\d.]+),(-?\d+),([\d.]+)|^# aborted", (ms / 1000 * 1.5 + 5) * TIME_SCALE)
        if not m or line.startswith("#"):
            raise RuntimeError("measurement aborted or no answer")
        return float(m.group(2))

    def position(self):
        self.send("p")
        _, m = self.wait_for(r"^P,(-?\d+),([-\d.]+)", 2)
        if not m:
            raise RuntimeError("no answer to 'p'")
        return int(m.group(1)), float(m.group(2))


def ask(prompt):
    return input(f"\n>>> {prompt}\n    [Enter] ").strip()


def ask_yes(prompt):
    while True:
        a = input(f"\n>>> {prompt} [y/n] ").strip().lower()
        if a in ("y", "yes", "n", "no"):
            return a.startswith("y")


def ask_float(prompt):
    while True:
        a = input(f"\n>>> {prompt} ").strip().replace(",", ".")
        try:
            return float(a)
        except ValueError:
            print("    please type a number")


def pct_err(measured, ref):
    return abs(measured - ref) / abs(ref) * 100.0 if ref else float("inf")


# ------------------------------------------------------------------ steps
def step_reset(b, res):
    ask("RESET test. Supply ON, motor connected. Watch the motor, then press and release the black RESET "
        "button on the Nucleo. Press Enter here right after releasing it.")
    line, _ = b.wait_for(r"motor OFF", 5)
    booted = line is not None
    b.query_info()
    duty0 = float(b.info.get("duty", "nan")) == 0.0
    rpm = b.measure(2000)
    still = abs(rpm) < 1.0
    seen = ask_yes("Did the motor stay completely still (no twitch) during and after the reset?")
    ok = booted and duty0 and still and seen
    res.append(("Motor off at reset", ok,
                f"boot banner {'seen' if booted else 'NOT seen'}, duty {b.info.get('duty')} %, "
                f"speed after boot {rpm:.2f} rpm, no twitch: {'yes' if seen else 'NO'}"))


def step_estop(b, res, test_duty):
    b.duty(test_duty)
    print(f"    motor running at {test_duty:g} %")
    ask("E-STOP test. Press Enter, then within 10 s press the blue B1 button on the Nucleo.")
    line, _ = b.wait_for(r"E-STOP", 10 * TIME_SCALE)
    time.sleep(0.5)
    rpm = b.measure(1000) if line else float("nan")
    b.stop()
    ok = line is not None and abs(rpm) < 1.0
    res.append(("Blue button e-stop", ok,
                f"e-stop {'reported' if line else 'NOT reported in 10 s'}, speed after it {rpm:.2f} rpm"))


def step_gear(b, res):
    b.stop()
    cpr = float(b.info.get("cpr", "1496"))
    ask("GEAR RATIO test. The motor is off. Put a tape mark on the output shaft or wheel. Press Enter, "
        "then turn the OUTPUT shaft by hand exactly 10 full turns in the direction it turned for + duty in the previous step.")
    b.send("z")
    b.wait_for(r"zeroed", 2)
    ask("Done turning 10 turns? Press Enter.")
    counts, revs = b.position()
    err = pct_err(abs(revs), 10.0)
    counts_per_rev = abs(counts) / 10.0
    detail = f"{counts} counts = {revs:.3f} turns (expected 10.000, CPR {cpr:g})"
    if err > GEAR_TOL and counts:
        ppr_x4 = 4 * 11
        detail += (f"; measured CPR {counts_per_rev:.1f} -> set GEAR_RATIO {counts_per_rev / ppr_x4:.2f}f "
                   f"in include/config.h (if ENCODER_PPR is 11)")
    if revs < 0:
        detail += "; counted NEGATIVE: swap encoder A/B or set ENCODER_INVERT 1"
    res.append(("Gear ratio / counts per turn (10 hand turns, within 1 %)", err <= GEAR_TOL and revs > 0, detail))


def step_direction(b, res, test_duty):
    out = {}
    for sign in (1, -1):
        b.duty(sign * test_duty)
        time.sleep(1.5)
        out[sign] = b.measure(1000)
        b.stop()
        time.sleep(1.0)
    fwd, rev = out[1], out[-1]
    ok = fwd > 1.0 and rev < -1.0
    detail = f"d +{test_duty:g} -> {fwd:.1f} rpm, d -{test_duty:g} -> {rev:.1f} rpm"
    if fwd < -1.0 and rev > 1.0:
        detail += "; signs reversed: swap encoder A/B or set ENCODER_INVERT 1"
    elif abs(fwd) <= 1.0 or abs(rev) <= 1.0:
        detail += "; no speed in one direction: check IN1/IN2 wiring, ENA jumper, encoder wiring"
    res.append(("Both directions turn, encoder sign correct", ok, detail))


def step_speed(b, res, duties, method, count_s):
    for d in duties:
        b.duty(d)
        print(f"    motor at {d:g} %, settling 2 s")
        time.sleep(2.0)
        if method == "tach":
            ask(f"SPEED at {d:g} %. Aim the tachometer at the tape mark on the output shaft. "
                "Press Enter, hold it there for 5 s.")
            rpm = b.measure(5000)
            ref = ask_float("Tachometer reading in rpm:")
            how = "tachometer"
        else:
            ask(f"SPEED at {d:g} %. Press Enter and count tape mark passes until the script says STOP "
                f"({count_s} s).")
            print("    counting... ", end="", flush=True)
            rpm = b.measure(count_s * 1000)
            print("STOP")
            n = ask_float("How many turns did you count?")
            ref = n * 60.0 / count_s
            how = f"{n:g} turns in {count_s} s"
        b.stop()
        time.sleep(1.0)
        err = pct_err(abs(rpm), abs(ref))
        res.append((f"Speed within 5 % at {d:g} % duty", err < SPEED_TOL,
                    f"firmware {rpm:.2f} rpm, reference {ref:.2f} rpm ({how}), error {err:.2f} %"))


def step_sweep(b, res, outdir, step, settle, meas):
    csv_path = outdir / "sweep.csv"
    png_path = outdir / "duty_vs_speed.png"
    print(f"    sweep running (step {step} %), any Ctrl+C stops the motor")
    b.drain()
    b.send(f"sweep {step} {settle} {meas}")
    rows, done = 0, False
    with open(csv_path, "w") as f:
        f.write("pass,duty_pct,rpm,counts,window_s\n")
        for line in b.lines(3600):
            if line.startswith("W,"):
                f.write(line[2:] + "\n")
                rows += 1
                if rows % 10 == 0:
                    print(f"    {rows} points, last: {line[2:]}")
            elif line.startswith("# sweep "):
                f.write(line + "\n")
            elif line.startswith("# done"):
                done = True
                break
            elif line.startswith("# aborted") or "E-STOP" in line:
                break
    plot_ok, plot_out = False, ""
    if rows:
        p = subprocess.run([sys.executable, str(Path(__file__).with_name("plot_duty_speed.py")),
                            str(csv_path), "-o", str(png_path)], capture_output=True, text=True)
        plot_ok = p.returncode == 0
        plot_out = p.stdout.strip() or p.stderr.strip()
        print("    " + plot_out.replace("\n", "\n    "))
    res.append(("Duty vs speed sweep + plot", done and plot_ok,
                f"{rows} points, {'complete' if done else 'NOT complete'}; {csv_path.name}, "
                f"{png_path.name if plot_ok else 'plot failed'}"
                + (f"; {plot_out.splitlines()[1]}; {plot_out.splitlines()[2]}" if plot_ok else "")))


# ------------------------------------------------------------------ main
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial port, e.g. /dev/ttyACM0 or COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--method", choices=["tach", "count"], default="tach",
                    help="speed reference: tachometer reading, or turns counted by eye")
    ap.add_argument("--count-seconds", type=int, default=30, help="counting window for --method count")
    ap.add_argument("--skip", default="", help="comma list of steps to skip: " + ",".join(STEPS))
    ap.add_argument("--step", type=int, default=2, help="sweep duty step in %%")
    ap.add_argument("--settle", type=int, default=800)
    ap.add_argument("--measure", type=int, default=700)
    ap.add_argument("--out", default="bench_results")
    a = ap.parse_args()
    skip = {s.strip() for s in a.skip.split(",") if s.strip()}

    outdir = Path(a.out) / dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    outdir.mkdir(parents=True, exist_ok=True)
    b = Bench(a.port, a.baud, outdir / "serial.log")
    res = []
    try:
        b.stop()
        print(b.query_info())
        cap = float(b.info.get("max_duty", "100"))
        test_duty = round(cap * 0.6)
        speed_duties = [round(cap * 0.5), round(cap * 0.75), round(cap), -round(cap * 0.75)]
        if a.method == "count":   # slow enough to count by eye
            speed_duties = [round(cap * 0.4), round(cap * 0.6), -round(cap * 0.6)]

        if "reset" not in skip:
            step_reset(b, res)
        if "estop" not in skip:
            step_estop(b, res, test_duty)
        if "direction" not in skip:
            step_direction(b, res, test_duty)
        if "gear" not in skip:
            step_gear(b, res)
        if "speed" not in skip:
            step_speed(b, res, speed_duties, a.method, a.count_seconds)
        if "sweep" not in skip:
            step_sweep(b, res, outdir, a.step, a.settle, a.measure)
    except KeyboardInterrupt:
        print("\ninterrupted")
        res.append(("Run completed", False, "interrupted with Ctrl+C"))
    except Exception as e:  # keep the summary and stop the motor whatever happened
        print(f"\nerror: {e}")
        res.append(("Run completed", False, str(e)))
    finally:
        b.stop()

    passed = all(ok for _, ok, _ in res) and bool(res)
    width = max(len(n) for n, _, _ in res) if res else 10
    print("\n" + "=" * 72)
    for name, ok, detail in res:
        print(f"{'PASS' if ok else 'FAIL'}  {name.ljust(width)}  {detail}")
    print("=" * 72)
    print("OVERALL:", "PASS" if passed else "FAIL")

    with open(outdir / "report.md", "w") as f:
        f.write(f"# Motor bench test {outdir.name}\n\n")
        f.write(f"Firmware: `{' '.join(f'{k}={v}' for k, v in b.info.items())}`  \n")
        f.write(f"Speed reference: {a.method}\n\n| Result | Check | Details |\n|---|---|---|\n")
        for name, ok, detail in res:
            f.write(f"| {'PASS' if ok else '**FAIL**'} | {name} | {detail} |\n")
        f.write(f"\n**Overall: {'PASS' if passed else 'FAIL'}**\n")
        if (outdir / "duty_vs_speed.png").exists():
            f.write("\n![duty vs speed](duty_vs_speed.png)\n")
    print(f"report: {outdir / 'report.md'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
