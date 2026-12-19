"""Plot the six raw IMU channels from a logger.py CSV file.

Loads all R-lines from a recorded CSV file, converts raw 16-bit LSB readings
to g and deg/s using the +-4 g / +-500 dps scale factors, prints per-axis means,
standard deviations, and lost-sample count, and displays or saves a 2-panel plot.

Usage:
    uv run analysis/plot_raw.py logs/still_60s.csv
    uv run analysis/plot_raw.py logs/still_60s.csv --save ../docs/figures/raw_60s.png
"""

import argparse
import os
import sys

import matplotlib.pyplot as plt
import numpy as np

# Scale factors at +-4 g and +-500 dps (D14)
ACC_G_PER_LSB = 0.000122
GYRO_DPS_PER_LSB = 0.0175


def load_raw_log(path):
    """Parse R-lines from a logger.py CSV into (t, seq, gyro_lsb, acc_lsb) arrays."""
    t_list = []
    seq_list = []
    gyro_list = []
    acc_list = []

    with open(path, "r", encoding="ascii") as f:
        for line in f:
            parts = line.strip().split(",")
            # Format: t_host,R,seq,gx,gy,gz,ax,ay,az[,...]
            if len(parts) < 9 or parts[1] != "R":
                continue
            try:
                t_list.append(float(parts[0]))
                seq_list.append(int(parts[2]))
                gyro_list.append([int(parts[3]), int(parts[4]), int(parts[5])])
                acc_list.append([int(parts[6]), int(parts[7]), int(parts[8])])
            except ValueError:
                continue

    if not t_list:
        raise RuntimeError(f"No R lines found in {path}")

    t = np.array(t_list, dtype=np.float64)
    t -= t[0]
    seq = np.array(seq_list, dtype=np.int64)
    gyro_lsb = np.array(gyro_list, dtype=np.float64)
    acc_lsb = np.array(acc_list, dtype=np.float64)
    return t, seq, gyro_lsb, acc_lsb


def main():
    """Load a raw CSV log, print summary statistics, and show/save the channel plot."""
    parser = argparse.ArgumentParser(description="Plot raw IMU channels from a CSV log.")
    parser.add_argument("logfile", help="CSV file recorded by host/logger.py")
    parser.add_argument("--save", help="Optional path to save the figure")
    args = parser.parse_args()

    t, seq, gyro_lsb, acc_lsb = load_raw_log(args.logfile)
    gyro_dps = gyro_lsb * GYRO_DPS_PER_LSB
    acc_g = acc_lsb * ACC_G_PER_LSB

    lost = int(np.sum((np.diff(seq) - 1) % 1000)) if len(seq) > 1 else 0
    rate = (len(t) - 1) / t[-1] if len(t) > 1 and t[-1] > 0 else 0.0

    print(f"File:     {args.logfile}")
    print(f"Samples:  {len(t)} ({t[-1]:.2f} s, {rate:.2f} Hz, lost={lost})")
    print("Accel [g]   mean:", np.round(acc_g.mean(axis=0), 4), " std:", np.round(acc_g.std(axis=0), 4))
    print("Accel [LSB] mean:", np.round(acc_lsb.mean(axis=0), 1), " std:", np.round(acc_lsb.std(axis=0), 1))
    print("Gyro  [dps] mean:", np.round(gyro_dps.mean(axis=0), 4), " std:", np.round(gyro_dps.std(axis=0), 4))
    print("Gyro  [LSB] mean:", np.round(gyro_lsb.mean(axis=0), 1), " std:", np.round(gyro_lsb.std(axis=0), 1))

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))

    for i, label in enumerate(("ax", "ay", "az")):
        ax1.plot(t, acc_g[:, i], label=label, linewidth=0.8)
    ax1.set_ylabel("Acceleration [g]")
    ax1.set_title(f"Raw IMU log: {os.path.basename(args.logfile)}")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper right")

    for i, label in enumerate(("gx", "gy", "gz")):
        ax2.plot(t, gyro_dps[:, i], label=label, linewidth=0.8)
    ax2.set_xlabel("Time [s]")
    ax2.set_ylabel("Angular rate [dps]")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right")

    fig.tight_layout()
    if args.save:
        save_dir = os.path.dirname(args.save)
        if save_dir:
            os.makedirs(save_dir, exist_ok=True)
        fig.savefig(args.save, dpi=150)
        print(f"Saved figure to {args.save}")
    else:
        plt.show()


if __name__ == "__main__":
    sys.exit(main())
