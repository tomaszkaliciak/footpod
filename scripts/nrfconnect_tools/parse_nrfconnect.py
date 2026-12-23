#!/usr/bin/env python3

import csv
import re
import struct
import sys
from pathlib import Path

IMU_UUID = "12345678123412341234123456789013"
EARTH_UUID = "12345678123412341234123456789014"

LINE_RE = re.compile(
    r"Notification received from [0-9A-Fa-f-]+.*?"
    r"(?:uuid[:= ]+(?P<uuid>[0-9A-Fa-f-]+).*?)?"
    r"value:\s*\(0x\)\s*(?P<hex>[0-9A-Fa-f-]+)",
    re.IGNORECASE,
)
UUID_RE = re.compile(r"12345678-?1234-?1234-?1234-?12345678901([34])", re.IGNORECASE)

IMU_HEADER = ["accel_x_g", "accel_y_g", "accel_z_g", "gyro_x_dps", "gyro_y_dps", "gyro_z_dps"]
EARTH_HEADER = ["earth_accel_x_g", "earth_accel_y_g", "earth_accel_z_g", "vx_ms", "vy_ms", "is_stationary"]


def write_csv(path: str, header: list[str], rows: list[list[float | int]]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)


def parse_log(input_path: str) -> tuple[list[list[float]], list[list[float | int]]]:
    imu_rows: list[list[float]] = []
    earth_rows: list[list[float | int]] = []
    current_uuid = IMU_UUID

    with open(input_path, "r", encoding="utf-8", errors="replace") as f:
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
                earth_rows.append([a / 1000.0, b / 1000.0, c / 1000.0, d / 1000.0, e / 1000.0, g])
            else:
                imu_rows.append([a / 1000.0, b / 1000.0, c / 1000.0, d / 10.0, e / 10.0, g / 10.0])

    return imu_rows, earth_rows


def main() -> None:
    if len(sys.argv) < 3:
        sys.exit(f"Usage: {Path(sys.argv[0]).name} <nrfconnect.txt> <imu.csv> [earth.csv]")

    input_path, imu_out = sys.argv[1], sys.argv[2]
    earth_out = sys.argv[3] if len(sys.argv) >= 4 else None

    imu_rows, earth_rows = parse_log(input_path)
    write_csv(imu_out, IMU_HEADER, imu_rows)
    print(f"IMU: {len(imu_rows)} rows -> {imu_out}")

    if earth_out:
        write_csv(earth_out, EARTH_HEADER, earth_rows)
        print(f"Earth: {len(earth_rows)} rows -> {earth_out}")
    elif earth_rows:
        print(f"Skipped {len(earth_rows)} earth rows (no output path given)")


if __name__ == "__main__":
    main()