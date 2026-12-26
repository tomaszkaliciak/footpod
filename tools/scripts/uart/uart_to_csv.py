# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial"]
# ///

"""
Collect IMU data from FootPod over UART (USB cable).

Output CSV columns:
    dt_s, ax_ms2, ay_ms2, az_ms2, gx_rad_s, gy_rad_s, gz_rad_s

Units (from UART printk):
    ax_ms2  = m/s^2   (from sensor units 1e-6 -> m/s^2)
    gx_rad_s = rad/s  (from sensor units 1e-6, optionally * pi/180 -> deg/s)
"""

import argparse
import csv
import re
import sys
import time
import serial

# Matches lines such as: "ax_u ay_u az_u gx_u gy_u gz_u steps" (with optional Zephyr log prefix)
LINE_RE = re.compile(
    r"(-?\d+)\s+(-?\d+)\s+(-?\d+)\s+(-?\d+)\s+(-?\d+)\s+(-?\d+)(?:\s+\d+)?\s*$"
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Collect IMU data over UART (USB) into a CSV file for replay_footpod."
    )
    parser.add_argument("--port", required=True, help="Serial port, e.g. /dev/ttyACM0 or COM5")
    parser.add_argument("--baud", type=int, default=115200, help="UART baud rate (default: 115200)")
    parser.add_argument("--out", required=True, help="Output CSV file name or path")
    parser.add_argument(
        "--dt",
        type=float,
        default=0.01,
        help="Default dt_s (e.g. 0.01 for 100 Hz), used unless --use-host-dt is set",
    )
    parser.add_argument(
        "--use-host-dt",
        action="store_true",
        help="Compute dt_s from host receive timestamps instead of fixed --dt",
    )
    parser.add_argument(
        "--gyro-unit",
        choices=("rad", "deg"),
        default="rad",
        help="Gyroscope unit in firmware log (default: rad, matching current main.c)",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Optional recording duration in seconds (0 = until Ctrl+C)",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    gyro_scale = 1.0 if args.gyro_unit == "rad" else 0.017453292519943295

    rows = 0
    prev_t = None
    start_t = time.monotonic()

    try:
        with serial.Serial(args.port, args.baud, timeout=1.0) as ser, open(
            args.out, "w", newline="", encoding="utf-8"
        ) as f:
            writer = csv.writer(f)
            writer.writerow(
                ["dt_s", "ax_ms2", "ay_ms2", "az_ms2", "gx_rad_s", "gy_rad_s", "gz_rad_s"]
            )

            print(f"Recording from {args.port} @ {args.baud} -> {args.out} (Ctrl+C to stop)")

            while True:
                if args.duration > 0 and (time.monotonic() - start_t) >= args.duration:
                    break

                raw = ser.readline()
                if not raw:
                    continue

                line = raw.decode("utf-8", errors="replace").strip()
                match = LINE_RE.search(line)
                if not match:
                    continue

                now_t = time.monotonic()
                if args.use_host_dt:
                    dt_s = args.dt if prev_t is None else max(0.001, min(0.5, now_t - prev_t))
                else:
                    dt_s = args.dt
                prev_t = now_t

                ax_u, ay_u, az_u, gx_u, gy_u, gz_u = (int(x) for x in match.groups())

                ax_ms2 = ax_u / 1_000_000.0
                ay_ms2 = ay_u / 1_000_000.0
                az_ms2 = az_u / 1_000_000.0
                gx_rad_s = (gx_u / 1_000_000.0) * gyro_scale
                gy_rad_s = (gy_u / 1_000_000.0) * gyro_scale
                gz_rad_s = (gz_u / 1_000_000.0) * gyro_scale
                
                writer.writerow(
                    [
                        f"{dt_s:.6f}",
                        f"{ax_ms2:.6f}",
                        f"{ay_ms2:.6f}",
                        f"{az_ms2:.6f}",
                        f"{gx_rad_s:.6f}",
                        f"{gy_rad_s:.6f}",
                        f"{gz_rad_s:.6f}",
                    ]
                )
                rows += 1

                if rows % 200 == 0:
                    f.flush()
                    print(f"\rSamples recorded: {rows}", end="", flush=True)

    except KeyboardInterrupt:
        pass
    except serial.SerialException as exc:
        print(f"\nSerial port error: {exc}", file=sys.stderr)
        return 1

    print(f"\nDone. Recorded {rows} samples to {args.out}.")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())