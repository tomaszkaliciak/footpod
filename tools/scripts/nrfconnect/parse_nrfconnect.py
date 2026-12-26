#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# ///

"""
Parse nRF Connect BLE log into Earth and Gyro frame CSVs.

Reads an nRF Connect notification log containing hex values for two
characteristics (Earth frame 0x10, Gyro frame 0x20) and writes CSVs.

Output Earth CSV columns:
    earth_accel_x_g, earth_accel_y_g, earth_accel_z_g, vx_ms, vy_ms, is_stationary
    Units: accel in g, velocity in m/s

Output Gyro CSV columns:
    gyro_x_dps, gyro_y_dps, gyro_z_dps, earth_accel_z_g, vy_ms, is_stationary
    Units: gyro in deg/s, accel in g, velocity in m/s

Usage:
    python parse_nrfconnect.py <nrfconnect.txt> <earth.csv> [gyro.csv]
"""

import csv
import re
import struct
import sys
from pathlib import Path

FRAME_EARTH = 0x10
FRAME_GYRO = 0x20

LINE_RE = re.compile(r"value:\s*\(0x\)\s*([0-9A-Fa-f-]+)", re.IGNORECASE)

EARTH_HEADER = ["earth_accel_x_g", "earth_accel_y_g", "earth_accel_z_g", "vx_ms", "vy_ms", "is_stationary"]
GYRO_HEADER = ["gyro_x_dps", "gyro_y_dps", "gyro_z_dps", "earth_accel_z_g", "vy_ms", "is_stationary"]


def write_csv(path: str, header: list[str], rows: list[list[float | int]]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)


def parse_log(input_path: str) -> tuple[list[list[float | int]], list[list[float | int]]]:
    earth_rows: list[list[float | int]] = []
    gyro_rows: list[list[float | int]] = []

    with open(input_path, "r", encoding="utf-8", errors="replace") as f:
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
                earth_rows.append([a / 1000.0, b / 1000.0, c / 1000.0, d / 1000.0, e / 1000.0, zupt])
            elif kind == FRAME_GYRO:
                gyro_rows.append([a / 10.0, b / 10.0, c / 10.0, d / 1000.0, e / 1000.0, zupt])

    return earth_rows, gyro_rows


def main() -> None:
    if len(sys.argv) < 3:
        sys.exit(f"Usage: {Path(sys.argv[0]).name} <nrfconnect.txt> <earth.csv> [gyro.csv]")

    input_path, earth_out = sys.argv[1], sys.argv[2]
    gyro_out = sys.argv[3] if len(sys.argv) >= 4 else None

    earth_rows, gyro_rows = parse_log(input_path)
    write_csv(earth_out, EARTH_HEADER, earth_rows)
    print(f"Earth: {len(earth_rows)} rows -> {earth_out}")

    if gyro_out:
        write_csv(gyro_out, GYRO_HEADER, gyro_rows)
        print(f"Gyro: {len(gyro_rows)} rows -> {gyro_out}")
    elif gyro_rows:
        print(f"Skipped {len(gyro_rows)} gyro rows (no output path given)")


if __name__ == "__main__":
    main()