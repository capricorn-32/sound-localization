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
RAW_RE = re.compile(r"^RAW([12])(?:,\s*[-+]?\d+)+$")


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


def parse_raw_line(line: str, t0: float) -> tuple[int, float, list[int]] | None:
    s = line.strip()
    if not RAW_RE.match(s):
        return None

    parts = s.split(",")
    if len(parts) < 2:
        return None

    mic = 1 if parts[0].startswith("RAW1") else 2
    try:
        values = [int(p.strip()) for p in parts[1:]]
    except ValueError:
        return None

    return mic, (time.time() - t0), values


def main() -> int:
    parser = argparse.ArgumentParser(description="Plot MIC1/MIC2 serial metrics in real time")
    parser.add_argument("--port", help="Serial port (e.g. /dev/cu.usbmodemXXXX)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--window", type=float, default=15.0, help="Time window in seconds")
    parser.add_argument("--fps", type=int, default=20, help="Plot refresh rate")
    parser.add_argument(
        "--raw-samples-window",
        type=int,
        default=1200,
        help="Number of raw amplitude points to keep in waveform plot",
    )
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

    raw_x1 = deque(maxlen=max(200, args.raw_samples_window))
    raw_y1 = deque(maxlen=max(200, args.raw_samples_window))
    raw_x2 = deque(maxlen=max(200, args.raw_samples_window))
    raw_y2 = deque(maxlen=max(200, args.raw_samples_window))
    raw_index = 0

    t0 = time.time()

    fig, axes = plt.subplots(4, 1, figsize=(12, 10), gridspec_kw={"height_ratios": [1, 1, 1, 1.2]})
    fig.suptitle(f"ESP32 Mic Metrics ({port} @ {args.baud})")

    labels = ["RMS", "Peak", "dBFS"]
    y_names = ["rms", "peak", "dbfs"]
    y_units = ["", "", " dB"]

    lines = []
    metric_axes = axes[:3]
    for i, ax in enumerate(metric_axes):
        l1, = ax.plot([], [], label="MIC1", linewidth=1.6)
        l2, = ax.plot([], [], label="MIC2", linewidth=1.6)
        ax.set_ylabel(labels[i] + y_units[i])
        ax.grid(True, alpha=0.25)
        ax.legend(loc="upper right")
        lines.append((l1, l2))

    metric_axes[-1].set_xlabel("Time (s)")

    raw_ax = axes[3]
    raw_l1, = raw_ax.plot([], [], label="MIC1 Raw", linewidth=1.0)
    raw_l2, = raw_ax.plot([], [], label="MIC2 Raw", linewidth=1.0)
    raw_ax.set_ylabel("Amplitude")
    raw_ax.set_xlabel("Raw Sample Index")
    raw_ax.grid(True, alpha=0.25)
    raw_ax.legend(loc="upper right")

    print(f"Listening on {port} @ {args.baud}. Close the plot window to stop.")

    def update(_frame: int):
        nonlocal raw_index

        for _ in range(300):
            raw = ser.readline()
            if not raw:
                break

            try:
                line = raw.decode("utf-8", errors="ignore").strip()
            except Exception:
                continue

            parsed = parse_line(line, t0)
            if parsed:
                mic, sample = parsed
                if mic == 1:
                    mic1.append(sample)
                elif mic == 2:
                    mic2.append(sample)
                continue

            parsed_raw = parse_raw_line(line, t0)
            if not parsed_raw:
                continue

            mic, _ts, values = parsed_raw
            for v in values:
                if mic == 1:
                    raw_x1.append(raw_index)
                    raw_y1.append(v)
                else:
                    raw_x2.append(raw_index)
                    raw_y2.append(v)
                raw_index += 1

        if not mic1.t and not mic2.t:
            return [l for pair in lines for l in pair] + [raw_l1, raw_l2]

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

            metric_axes[idx].set_xlim(xmin, xmax)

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
                metric_axes[idx].set_ylim(ymin - pad, ymax + pad)

        if raw_x1 or raw_x2:
            raw_l1.set_data(list(raw_x1), list(raw_y1))
            raw_l2.set_data(list(raw_x2), list(raw_y2))

            x_candidates = []
            y_candidates = []
            if raw_x1:
                x_candidates.extend(raw_x1)
                y_candidates.extend(raw_y1)
            if raw_x2:
                x_candidates.extend(raw_x2)
                y_candidates.extend(raw_y2)

            raw_ax.set_xlim(min(x_candidates), max(x_candidates) + 1)
            ymin = min(y_candidates)
            ymax = max(y_candidates)
            if ymin == ymax:
                pad = 1.0 if ymax == 0 else abs(ymax) * 0.1
            else:
                pad = (ymax - ymin) * 0.15
            raw_ax.set_ylim(ymin - pad, ymax + pad)

        return [l for pair in lines for l in pair] + [raw_l1, raw_l2]

    _ani = FuncAnimation(fig, update, interval=int(1000 / max(1, args.fps)), blit=False)

    try:
        plt.tight_layout()
        plt.show()
    finally:
        ser.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
