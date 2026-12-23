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

IMU_UUID = "12345678123412341234123456789013"
EARTH_UUID = "12345678123412341234123456789014"

LINE_RE = re.compile(
    r"Notification received from [0-9A-Fa-f-]+.*?"
    r"(?:uuid[:= ]+(?P<uuid>[0-9A-Fa-f-]+).*?)?"
    r"value:\s*\(0x\)\s*(?P<hex>[0-9A-Fa-f-]+)",
    re.IGNORECASE,
)
UUID_RE = re.compile(r"12345678-?1234-?1234-?1234-?12345678901([34])", re.IGNORECASE)


def parse_log(input_path: Path) -> tuple[pd.DataFrame, pd.DataFrame]:
    imu_rows = []
    earth_rows = []
    current_uuid = IMU_UUID

    with input_path.open("r", encoding="utf-8", errors="replace") as f:
        for line in f:
            if m_uuid := UUID_RE.search(line):
                current_uuid = IMU_UUID if m_uuid.group(1) == "3" else EARTH_UUID

            m = LINE_RE.search(line)
            if not m:
                continue

            try:
                data = bytes.fromhex(m.group("hex").replace("-", ""))
            except ValueError:
                continue

            if len(data) < 12:
                continue

            stream = (m.group("uuid") or "").replace("-", "").lower() or current_uuid
            a, b, c, d, e, g = struct.unpack("<hhhhhh", data[:12])

            if stream == EARTH_UUID:
                earth_rows.append({
                    "sample": len(earth_rows),
                    "earth_accel_x_g": a / 1000.0,
                    "earth_accel_y_g": b / 1000.0,
                    "earth_accel_z_g": c / 1000.0,
                    "vx_ms": d / 1000.0,
                    "vy_ms": e / 1000.0,
                    "is_stationary": g,
                })
            else:
                imu_rows.append({
                    "sample": len(imu_rows),
                    "accel_x_g": a / 1000.0,
                    "accel_y_g": b / 1000.0,
                    "accel_z_g": c / 1000.0,
                    "gyro_x_dps": d / 10.0,
                    "gyro_y_dps": e / 10.0,
                    "gyro_z_dps": g / 10.0,
                })

    return pd.DataFrame(imu_rows), pd.DataFrame(earth_rows)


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
        axes[2, col_idx].set_xlabel("Sample (~100 ms)")
        secax = axes[2, col_idx].secondary_xaxis(
            "top", functions=(lambda x: x * 0.1, lambda t: t / 0.1)
        )
        secax.set_xlabel("Time [s]")

    if INTERACTIVE:
        cursor = mplcursors.cursor(lines, hover=False)

        @cursor.connect("add")
        def on_add(sel):
            idx = int(round(sel.target[0]))
            unit = sel.artist.get_label()
            sel.annotation.set_text(f"Sample {idx} ({idx * 0.1:.2f} s)\n{sel.target[1]:.3f} {unit}")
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
    parser = argparse.ArgumentParser(description="Parse nRF Connect BLE log and plot IMU/Earth data.")
    parser.add_argument("input", help="Input nRF Connect log file")
    parser.add_argument("--csv", metavar="IMU.csv", help="Output CSV for raw IMU")
    parser.add_argument("--earth-csv", metavar="EARTH.csv", help="Output CSV for Earth-frame data")
    parser.add_argument("--output", metavar="OUT.png", help="Output PNG for IMU plot")
    parser.add_argument("--earth-output", metavar="EARTH.png", help="Output PNG for Earth plot")
    args = parser.parse_args()

    input_path = Path(args.input)
    if not input_path.exists():
        sys.exit(f"File not found: {input_path}")

    imu_df, earth_df = parse_log(input_path)
    print(f"Parsed: {len(imu_df)} IMU, {len(earth_df)} Earth")

    if imu_df.empty and earth_df.empty:
        sys.exit("No valid frames found.")

    if not imu_df.empty:
        print("\nIMU stats:")
        print(imu_df.describe().round(3))
        if args.csv:
            imu_df.to_csv(args.csv, index=False)
            print(f"Saved CSV: {args.csv}")

    if not earth_df.empty:
        print("\nEarth stats:")
        print(earth_df.describe().round(3))
        if args.earth_csv:
            earth_df.to_csv(args.earth_csv, index=False)
            print(f"Saved CSV: {args.earth_csv}")

    imu_channels = [
        ("accel_x_g", "Acc X", "g", "tab:red"),
        ("accel_y_g", "Acc Y", "g", "tab:green"),
        ("accel_z_g", "Acc Z", "g", "tab:blue"),
        ("gyro_x_dps", "Gyro X", "deg/s", "tab:red"),
        ("gyro_y_dps", "Gyro Y", "deg/s", "tab:green"),
        ("gyro_z_dps", "Gyro Z", "deg/s", "tab:blue"),
    ]
    earth_channels = [
        ("earth_accel_x_g", "Earth Acc X", "g", "tab:red"),
        ("earth_accel_y_g", "Earth Acc Y", "g", "tab:green"),
        ("earth_accel_z_g", "Earth Acc Z", "g", "tab:blue"),
        ("vx_ms", "Vx", "m/s", "tab:orange"),
        ("vy_ms", "Vy", "m/s", "tab:purple"),
        ("is_stationary", "ZUPT", "bool", "tab:gray"),
    ]

    imu_out = Path(args.output) if args.output else None
    earth_out = Path(args.earth_output) if args.earth_output else None

    plot_grid(
        imu_df, f"Raw IMU - {input_path.name}", imu_channels,
        imu_out, input_path.with_name(f"{input_path.stem}_imu.png"),
    )
    plot_grid(
        earth_df, f"Earth Frame - {input_path.name}", earth_channels,
        earth_out, input_path.with_name(f"{input_path.stem}_earth.png"),
    )


if __name__ == "__main__":
    main()