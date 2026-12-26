#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "pandas",
#     "matplotlib",
#     "mplcursors",
#     "PyQt6",
# ]
# ///

"""
Plot Earth and Gyro BLE frames from an nRF Connect notification log.

Parses hex notification values for Earth frame (0x10) and Gyro frame (0x20),
plots each channel, and optionally saves CSVs and PNGs.

Units match parse_nrfconnect.py output:
    Earth: accel in g, velocity in m/s
    Gyro:  gyro in deg/s, accel in g, velocity in m/s

Usage:
    python nrfconnect_plot.py <nrfconnect.txt> [--earth-csv EARTH.csv]
        [--gyro-csv GYRO.csv] [--earth-output EARTH.png]
        [--gyro-output GYRO.png]
"""

import argparse
import re
import struct
import sys
from pathlib import Path

import matplotlib
import pandas as pd

try:
    matplotlib.use("qtagg")
    INTERACTIVE = True
except Exception:
    matplotlib.use("Agg")
    INTERACTIVE = False

import matplotlib.pyplot as plt
import mplcursors

FRAME_EARTH = 0x10
FRAME_GYRO = 0x20
DT_S = 0.1

LINE_RE = re.compile(r"value:\s*\(0x\)\s*([0-9A-Fa-f-]+)", re.IGNORECASE)


def parse_log(input_path: Path) -> tuple[pd.DataFrame, pd.DataFrame]:
    earth_rows = []
    gyro_rows = []

    with input_path.open("r", encoding="utf-8", errors="replace") as f:
        for line in f:
            m = LINE_RE.search(line)
            if not m:
                continue

            try:
                data = bytes.fromhex(m.group(1).replace("-", ""))
            except ValueError:
                continue

            if len(data) < 12:
                continue

            a, b, c, d, e, flags = struct.unpack("<hhhhhh", data[:12])
            kind = flags & 0xF0
            zupt = flags & 0x01

            if kind == FRAME_EARTH:
                earth_rows.append({
                    "sample": len(earth_rows),
                    "earth_accel_x_g": a / 1000.0,
                    "earth_accel_y_g": b / 1000.0,
                    "earth_accel_z_g": c / 1000.0,
                    "vx_ms": d / 1000.0,
                    "vy_ms": e / 1000.0,
                    "is_stationary": zupt,
                })
            elif kind == FRAME_GYRO:
                gyro_rows.append({
                    "sample": len(gyro_rows),
                    "gyro_x_dps": a / 10.0,
                    "gyro_y_dps": b / 10.0,
                    "gyro_z_dps": c / 10.0,
                    "earth_accel_z_g": d / 1000.0,
                    "vy_ms": e / 1000.0,
                    "is_stationary": zupt,
                })

    return pd.DataFrame(earth_rows), pd.DataFrame(gyro_rows)


def plot_grid(
    df: pd.DataFrame,
    suptitle: str,
    channels: list[tuple[str, str, str, str]],
    output_path: Path | None,
    fallback_path: Path,
) -> None:
    if df.empty:
        return

    fig, axes = plt.subplots(3, 2, figsize=(14, 9), sharex=True)
    fig.suptitle(suptitle, fontsize=13)

    lines = []
    for ax, (col, title, unit, color) in zip(axes.flat, channels):
        line, = ax.plot(
            df["sample"], df[col], color=color, linewidth=1.2,
            marker="o", markersize=2, label=unit,
        )
        lines.append(line)
        ax.axhline(0, color="black", linewidth=0.8, linestyle="--", alpha=0.5)
        ax.set_title(title, fontsize=10, fontweight="bold")
        ax.set_ylabel(unit)
        ax.grid(True, alpha=0.4)

    for col_idx in (0, 1):
        axes[2, col_idx].set_xlabel(f"Sample (~{int(DT_S * 1000)} ms)")
        secax = axes[2, col_idx].secondary_xaxis(
            "top", functions=(lambda x: x * DT_S, lambda t: t / DT_S)
        )
        secax.set_xlabel("Time [s]")

    if INTERACTIVE:
        cursor = mplcursors.cursor(lines, hover=False)

        @cursor.connect("add")
        def on_add(sel):
            idx = int(round(sel.target[0]))
            unit = sel.artist.get_label()
            sel.annotation.set_text(f"Sample {idx} ({idx * DT_S:.2f} s)\n{sel.target[1]:.3f} {unit}")
            sel.annotation.get_bbox_patch().set(fc="white", alpha=0.9)

    fig.tight_layout()

    if output_path:
        fig.savefig(output_path, dpi=150, bbox_inches="tight")
        print(f"Saved plot: {output_path}")
    elif INTERACTIVE:
        plt.show()
    else:
        fig.savefig(fallback_path, dpi=150, bbox_inches="tight")
        print(f"Saved plot: {fallback_path}")

    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Parse nRF Connect BLE log and plot Earth/Gyro frames.")
    parser.add_argument("input", help="Input nRF Connect log file")
    parser.add_argument("--earth-csv", metavar="EARTH.csv", help="Output CSV for Earth frames")
    parser.add_argument("--gyro-csv", metavar="GYRO.csv", help="Output CSV for Gyro frames")
    parser.add_argument("--earth-output", metavar="EARTH.png", help="Output PNG for Earth plot")
    parser.add_argument("--gyro-output", metavar="GYRO.png", help="Output PNG for Gyro plot")
    args = parser.parse_args()

    input_path = Path(args.input)
    if not input_path.exists():
        sys.exit(f"File not found: {input_path}")

    earth_df, gyro_df = parse_log(input_path)
    print(f"Parsed: {len(earth_df)} Earth, {len(gyro_df)} Gyro")

    if earth_df.empty and gyro_df.empty:
        sys.exit("No valid frames found.")

    if not earth_df.empty:
        print("\nEarth stats:")
        print(earth_df.describe().round(3))
        if args.earth_csv:
            earth_df.to_csv(args.earth_csv, index=False)
            print(f"Saved CSV: {args.earth_csv}")

    if not gyro_df.empty:
        print("\nGyro stats:")
        print(gyro_df.describe().round(3))
        if args.gyro_csv:
            gyro_df.to_csv(args.gyro_csv, index=False)
            print(f"Saved CSV: {args.gyro_csv}")

    earth_channels = [
        ("earth_accel_x_g", "Earth Acc X", "g", "tab:red"),
        ("earth_accel_y_g", "Earth Acc Y", "g", "tab:green"),
        ("earth_accel_z_g", "Earth Acc Z", "g", "tab:blue"),
        ("vx_ms", "Vx", "m/s", "tab:orange"),
        ("vy_ms", "Vy", "m/s", "tab:purple"),
        ("is_stationary", "ZUPT", "bool", "tab:gray"),
    ]
    gyro_channels = [
        ("gyro_x_dps", "Gyro X", "deg/s", "tab:red"),
        ("gyro_y_dps", "Gyro Y", "deg/s", "tab:green"),
        ("gyro_z_dps", "Gyro Z", "deg/s", "tab:blue"),
        ("earth_accel_z_g", "Earth Acc Z", "g", "tab:cyan"),
        ("vy_ms", "Vy", "m/s", "tab:purple"),
        ("is_stationary", "ZUPT", "bool", "tab:gray"),
    ]

    earth_out = Path(args.earth_output) if args.earth_output else None
    gyro_out = Path(args.gyro_output) if args.gyro_output else None

    plot_grid(
        earth_df, f"Earth Frame - {input_path.name}", earth_channels,
        earth_out, input_path.with_name(f"{input_path.stem}_earth.png"),
    )
    plot_grid(
        gyro_df, f"Gyro Frame - {input_path.name}", gyro_channels,
        gyro_out, input_path.with_name(f"{input_path.stem}_gyro.png"),
    )


if __name__ == "__main__":
    main()