#!/usr/bin/env python3
"""Plot duty cycle vs speed from a sweep CSV and mark the dead zone.

    pip install matplotlib
    python3 tools/plot_duty_speed.py sweep.csv                 # writes sweep.png next to it
    python3 tools/plot_duty_speed.py sweep.csv -o docs/duty_vs_speed.png --min-rpm 2

Dead zone: the duty band around 0 where the motor does not turn. A point counts as "moving" when
|rpm| > max(--min-rpm, 1 % of the top speed). For each direction the script reports
  start duty: lowest duty that starts the motor from rest (rising sweep, static friction)
  stop duty:  lowest duty that keeps it turning (falling sweep, kinetic friction)
and a straight-line fit rpm = k * (duty - d0) over the moving points, for feed-forward.
"""
import argparse
import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

RISING = "#257de0"    # categorical slot 1
FALLING = "#f47230"   # categorical slot 2
INK, INK2, GRID, ZONE = "#191919", "#666666", "#e6e6e6", "#ededed"


def load(path):
    rows = {}
    with open(path, newline="") as f:
        for r in csv.DictReader(line for line in f if not line.startswith("#")):
            rows.setdefault(r["pass"], []).append((float(r["duty_pct"]), float(r["rpm"])))
    return rows


def first_moving(points, thr):
    moving = [abs(d) for d, v in points if abs(v) > thr and d != 0]
    return min(moving) if moving else None


def fit(points, thr):
    pts = [(abs(d), abs(v)) for d, v in points if abs(v) > thr]
    if len(pts) < 2:
        return None
    n = len(pts)
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    if sxx == 0:
        return None
    k = sum((p[0] - mx) * (p[1] - my) for p in pts) / sxx
    return k, mx - my / k   # slope rpm per %, x-intercept (duty where the fit reaches 0 rpm)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("-o", "--out")
    ap.add_argument("--min-rpm", type=float, default=1.0)
    ap.add_argument("--title", default="Duty cycle vs speed")
    a = ap.parse_args()

    rows = load(a.csv)
    allv = [abs(v) for pts in rows.values() for _, v in pts]
    if not allv:
        print("no sweep points in", a.csv, file=sys.stderr)
        return 1
    thr = max(a.min_rpm, 0.01 * max(allv))

    summary = {}
    for direction in ("fwd", "rev"):
        up, down = rows.get(f"{direction}_up", []), rows.get(f"{direction}_down", [])
        summary[direction] = {
            "start": first_moving(up, thr),
            "stop": first_moving(down, thr),
            "fit": fit(up + down, thr),
        }

    fig, ax = plt.subplots(figsize=(8, 5), dpi=150)
    fs = summary["fwd"]["start"] or 0.0
    rs = summary["rev"]["start"] or 0.0
    ax.axvspan(-rs, fs, color=ZONE, zorder=0, lw=0)
    ax.text(0, 0.97, f"dead zone\n-{rs:g} % .. +{fs:g} %", transform=ax.get_xaxis_transform(),
            ha="center", va="top", fontsize=9, color=INK2, zorder=5,
            bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=GRID))
    for direction in ("fwd", "rev"):
        for kind, color, label, z in (("down", FALLING, "duty falling (coasting down)", 3),
                                      ("up", RISING, "duty rising (start from rest)", 4)):
            pts = sorted(rows.get(f"{direction}_{kind}", []))
            if not pts:
                continue
            ax.plot([p[0] for p in pts], [p[1] for p in pts], color=color, lw=2, marker="o", ms=3.5,
                    label=label if direction == "fwd" else None, zorder=z)
        stop = summary[direction]["stop"]
        if stop:
            x = stop if direction == "fwd" else -stop
            ax.axvline(x, color=FALLING, lw=1, ls="--", zorder=2)
    ax.axhline(0, color=INK2, lw=0.8)
    ax.axvline(0, color=INK2, lw=0.8)
    dmax = max(abs(d) for pts in rows.values() for d, _ in pts)
    ax.set_xlim(-dmax - 3, dmax + 3)
    ax.set_xlabel("duty cycle (%)   negative = reverse", color=INK)
    ax.set_ylabel("output shaft speed (rpm)", color=INK)
    ax.set_title(a.title, color=INK, loc="left")
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.tick_params(colors=INK2)
    handles, labels = ax.get_legend_handles_labels()
    ax.legend(handles[::-1], labels[::-1], frameon=False, loc="lower right", fontsize=9)
    ax.text(1.0, -0.13, "dashed: stop duty (falling sweep)", transform=ax.transAxes, ha="right",
            fontsize=8, color=INK2)
    fig.tight_layout()
    out = Path(a.out) if a.out else Path(a.csv).with_suffix(".png")
    fig.savefig(out)

    print(f"moving threshold: {thr:.2f} rpm")
    for direction, s in summary.items():
        f = s["fit"]
        fit_txt = f"rpm = {f[0]:.2f} * (|duty| - {f[1]:.1f} %)" if f else "n/a"
        print(f"{direction}: start duty {s['start']} %, stop duty {s['stop']} %, fit {fit_txt}")
    print("saved", out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
