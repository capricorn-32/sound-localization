#!/usr/bin/env python3
"""
Real-time serial plotter for sound_localization firmware output.

Expected input lines from ESP32:
  MIC1 | RMS:  123.4 | Peak:   4567 | dBFS: -23.1
  MIC2 | RMS:  130.2 | Peak:   4999 | dBFS: -22.8
"""

from __future__ import annotations

import argparse
import re
import sys
import time
from collections import deque
from dataclasses import dataclass

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import serial
import serial.tools.list_ports

LINE_RE = re.compile(
    r"^MIC([12])\s*\|\s*RMS:\s*([-+]?\d*\.?\d+)\s*\|\s*"
    r"Peak:\s*([-+]?\d*\.?\d+)\s*\|\s*dBFS:\s*([-+]?\d*\.?\d+)"
)


@dataclass
class Sample:
    t: float
    rms: float
    peak: float
    dbfs: float


class Series:
    def __init__(self, maxlen: int) -> None:
        self.t = deque(maxlen=maxlen)
        self.rms = deque(maxlen=maxlen)
        self.peak = deque(maxlen=maxlen)
        self.dbfs = deque(maxlen=maxlen)

    def append(self, sample: Sample) -> None:
        self.t.append(sample.t)
        self.rms.append(sample.rms)
        self.peak.append(sample.peak)
        self.dbfs.append(sample.dbfs)


def auto_detect_port() -> str | None:
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None

    preferred = [
        "usb",
        "uart",
        "cp210",
        "ch340",
        "wch",
        "esp",
    ]

    scored = []
    for p in ports:
        hay = f"{p.device} {p.description} {p.manufacturer}".lower()
        score = sum(1 for token in preferred if token in hay)
        scored.append((score, p.device))

    scored.sort(reverse=True)
    return scored[0][1]


def parse_line(line: str, t0: float) -> tuple[int, Sample] | None:
    m = LINE_RE.match(line.strip())
    if not m:
        return None

    mic = int(m.group(1))
    now = time.time() - t0
    sample = Sample(
        t=now,
        rms=float(m.group(2)),
        peak=float(m.group(3)),
        dbfs=float(m.group(4)),
    )
    return mic, sample


def main() -> int:
    parser = argparse.ArgumentParser(description="Plot MIC1/MIC2 serial metrics in real time")
    parser.add_argument("--port", help="Serial port (e.g. /dev/cu.usbmodemXXXX)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--window", type=float, default=15.0, help="Time window in seconds")
    parser.add_argument("--fps", type=int, default=20, help="Plot refresh rate")
    args = parser.parse_args()

    port = args.port or auto_detect_port()
    if not port:
        print("No serial port found. Connect ESP32 or pass --port.", file=sys.stderr)
        return 1

    try:
        ser = serial.Serial(port, args.baud, timeout=0.02)
    except serial.SerialException as exc:
        print(f"Failed to open serial port {port}: {exc}", file=sys.stderr)
        return 1

    max_points = max(200, int(args.window * args.fps * 3))
    mic1 = Series(max_points)
    mic2 = Series(max_points)

    t0 = time.time()

    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    fig.suptitle(f"ESP32 Mic Metrics ({port} @ {args.baud})")

    labels = ["RMS", "Peak", "dBFS"]
    y_names = ["rms", "peak", "dbfs"]
    y_units = ["", "", " dB"]

    lines = []
    for i, ax in enumerate(axes):
        l1, = ax.plot([], [], label="MIC1", linewidth=1.6)
        l2, = ax.plot([], [], label="MIC2", linewidth=1.6)
        ax.set_ylabel(labels[i] + y_units[i])
        ax.grid(True, alpha=0.25)
        ax.legend(loc="upper right")
        lines.append((l1, l2))

    axes[-1].set_xlabel("Time (s)")

    print(f"Listening on {port} @ {args.baud}. Close the plot window to stop.")

    def update(_frame: int):
        for _ in range(300):
            raw = ser.readline()
            if not raw:
                break

            try:
                line = raw.decode("utf-8", errors="ignore").strip()
            except Exception:
                continue

            parsed = parse_line(line, t0)
            if not parsed:
                continue

            mic, sample = parsed
            if mic == 1:
                mic1.append(sample)
            elif mic == 2:
                mic2.append(sample)

        if not mic1.t and not mic2.t:
            return [l for pair in lines for l in pair]

        now = time.time() - t0
        xmin = max(0.0, now - args.window)
        xmax = xmin + args.window

        for idx, name in enumerate(y_names):
            l1, l2 = lines[idx]
            t1 = list(mic1.t)
            t2 = list(mic2.t)
            y1 = list(getattr(mic1, name))
            y2 = list(getattr(mic2, name))
            l1.set_data(t1, y1)
            l2.set_data(t2, y2)

            axes[idx].set_xlim(xmin, xmax)

            candidates = []
            if y1:
                candidates.extend(y1)
            if y2:
                candidates.extend(y2)

            if candidates:
                ymin = min(candidates)
                ymax = max(candidates)
                if ymin == ymax:
                    pad = 1.0 if ymax == 0 else abs(ymax) * 0.1
                else:
                    pad = (ymax - ymin) * 0.15
                axes[idx].set_ylim(ymin - pad, ymax + pad)

        return [l for pair in lines for l in pair]

    _ani = FuncAnimation(fig, update, interval=int(1000 / max(1, args.fps)), blit=False)

    try:
        plt.tight_layout()
        plt.show()
    finally:
        ser.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
