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
Plot raw IMU channels from a UART CSV file.

Reads a CSV produced by tools/scripts/uart/uart_to_csv.py and plots
accelerometer and gyroscope channels in a 3x2 grid with interactive cursor.

Input CSV columns (from uart_to_csv.py):
    dt_s, ax_ms2, ay_ms2, az_ms2, gx_rad_s, gy_rad_s, gz_rad_s
    Units: accel in m/s^2, gyro in rad/s (optionally converted to deg/s with --gyro-deg)

Usage:
    python uart_csv_plot.py <input.csv> [--output OUT.png] [--gyro-deg]
"""

import argparse
import sys
from pathlib import Path

import matplotlib
import numpy as np
import pandas as pd

try:
    matplotlib.use("qtagg")
    INTERACTIVE = True
except Exception:
    matplotlib.use("Agg")
    INTERACTIVE = False

import matplotlib.pyplot as plt
import mplcursors

RAD_TO_DEG = 57.29577951308232
G_MS2 = 9.80665


def load_csv(input_path: Path, gyro_deg: bool) -> pd.DataFrame:
    df = pd.read_csv(input_path)
    if df.empty:
        return df

    required = {
        "dt_s",
        "ax_ms2",
        "ay_ms2",
        "az_ms2",
        "gx_rad_s",
        "gy_rad_s",
        "gz_rad_s",
    }
    missing = required - set(df.columns)
    if missing:
        raise ValueError(f"Missing CSV columns: {', '.join(sorted(missing))}")

    df = df.copy()
    df["sample"] = np.arange(len(df))

    dt = df["dt_s"].astype(float).to_numpy(copy=True)
    if len(dt) > 0:
        dt[0] = 0.0
    df["time_s"] = np.cumsum(dt)

    df["a_norm_ms2"] = np.sqrt(
        df["ax_ms2"] ** 2 + df["ay_ms2"] ** 2 + df["az_ms2"] ** 2
    )

    if gyro_deg:
        df["gx_plot"] = df["gx_rad_s"] * RAD_TO_DEG
        df["gy_plot"] = df["gy_rad_s"] * RAD_TO_DEG
        df["gz_plot"] = df["gz_rad_s"] * RAD_TO_DEG
        df["gyro_unit"] = "deg/s"
    else:
        df["gx_plot"] = df["gx_rad_s"]
        df["gy_plot"] = df["gy_rad_s"]
        df["gz_plot"] = df["gz_rad_s"]
        df["gyro_unit"] = "rad/s"

    return df


def plot_grid(
    df: pd.DataFrame,
    suptitle: str,
    channels: list[tuple[str, str, str, str, float | None]],
    output_path: Path | None,
    fallback_path: Path,
) -> None:
    if df.empty:
        return

    fig, axes = plt.subplots(3, 2, figsize=(14, 9), sharex=True)
    fig.suptitle(suptitle, fontsize=13)

    t = df["time_s"].to_numpy()
    samples = df["sample"].to_numpy()

    lines = []
    for ax, (col, title, unit, color, ref_val) in zip(axes.flat, channels):
        line, = ax.plot(
            samples,
            df[col],
            color=color,
            linewidth=1.2,
            marker="o",
            markersize=2,
            label=unit,
        )
        lines.append(line)
        if ref_val is not None:
            ax.axhline(ref_val, color="black", linewidth=0.8, linestyle="--", alpha=0.5)
        ax.set_title(title, fontsize=10, fontweight="bold")
        ax.set_ylabel(unit)
        ax.grid(True, alpha=0.4)

    mean_dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.0
    dt_label = f"~{mean_dt * 1000:.1f} ms" if mean_dt > 0 else "dt_s"

    for col_idx in (0, 1):
        axes[2, col_idx].set_xlabel(f"Sample ({dt_label})")
        if len(t) > 1 and t[-1] > 0:
            xp = samples
            fp = t
            secax = axes[2, col_idx].secondary_xaxis(
                "top",
                functions=(
                    lambda x, xp=xp, fp=fp: np.interp(x, xp, fp),
                    lambda s, xp=xp, fp=fp: np.interp(s, fp, xp),
                ),
            )
            secax.set_xlabel("Time [s]")

    if INTERACTIVE:
        cursor = mplcursors.cursor(lines, hover=False)

        @cursor.connect("add")
        def on_add(sel):
            idx = int(np.clip(round(sel.target[0]), 0, len(t) - 1))
            unit = sel.artist.get_label()
            sel.annotation.set_text(
                f"Sample {idx} ({t[idx]:.2f} s)\n{sel.target[1]:.3f} {unit}"
            )
            sel.annotation.get_bbox_patch().set(fc="white", alpha=0.9)

    fig.tight_layout()

    if output_path is not None:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output_path, dpi=150, bbox_inches="tight")
        print(f"Saved plot: {output_path}")
    elif INTERACTIVE:
        plt.show()
    else:
        fallback_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(fallback_path, dpi=150, bbox_inches="tight")
        print(f"Saved plot: {fallback_path}")

    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Parse UART IMU CSV and plot channels.")
    parser.add_argument("input", help="Input CSV file recorded by uart_to_csv.py")
    parser.add_argument("--output", metavar="OUT.png", help="Output PNG path")
    parser.add_argument(
        "--gyro-deg",
        action="store_true",
        help="Convert gyroscope from rad/s to deg/s",
    )
    args = parser.parse_args()

    input_path = Path(args.input)
    if not input_path.exists():
        sys.exit(f"File not found: {input_path}")

    df = load_csv(input_path, gyro_deg=args.gyro_deg)
    if df.empty:
        sys.exit("No data rows found.")

    print(f"Loaded: {len(df)} samples (duration ~{df['time_s'].iloc[-1]:.2f} s)")
    gyro_unit = df["gyro_unit"].iloc[0]

    channels = [
        ("ax_ms2", "Accel X", "m/s²", "tab:red", 0.0),
        ("gx_plot", "Gyro X", gyro_unit, "tab:red", 0.0),
        ("ay_ms2", "Accel Y", "m/s²", "tab:green", 0.0),
        ("gy_plot", "Gyro Y", gyro_unit, "tab:green", 0.0),
        ("az_ms2", "Accel Z", "m/s²", "tab:blue", 0.0),
        ("gz_plot", "Gyro Z", gyro_unit, "tab:blue", 0.0),
    ]
    # W 6-panelowej siatce można też łatwo zamienić jeden kanał na a_norm_ms2 (z G_MS2 jako linią odniesienia).
    _ = G_MS2

    out_path = Path(args.output) if args.output else None
    fallback_path = input_path.with_name(f"{input_path.stem}_uart.png")

    plot_grid(
        df,
        f"UART IMU Log - {input_path.name}",
        channels,
        out_path,
        fallback_path,
    )


if __name__ == "__main__":
    main()