"""Compute View 1 (1 s window) and View 2 (60 s scenario) energy tables.

Reads measured timing and cycle numbers directly from docs/measurements.md
using the course brief's power model:
    P_active = 0.5 mW/MHz * 80 MHz = 40 mW
    P_sleep  = 15 uW
    E        = P * t

Prints:
  - View 1: per-1-second pointing window (120 samples) for Algorithm A vs B
    and Blocking TX vs DMA TX (t_act, active fraction, E_act, E_sleep,
    E_window, and the algorithm's percentage share of active energy).
  - View 2: 60 s presentation scenario (40 s pointing + 5 s idle timeout +
    15 s Stop 2 sleep vs. 60 s continuous active pointing).

Every report energy number comes directly from this script to prevent manual
calculation errors. Pass --demo only to verify script formatting with clearly
marked illustrative estimates before real hardware measurements are logged.

Usage:
    uv run analysis/energy.py
    uv run analysis/energy.py --plot ../docs/figures/energy_breakdown.png
    uv run analysis/energy.py --demo
"""

import argparse
import os
import sys

import matplotlib.pyplot as plt
import numpy as np

# Course brief power model constants (BLUEPRINT §4)
CPU_FREQ_MHZ = 80.0
P_ACTIVE_MW = 0.5 * CPU_FREQ_MHZ       # 40.0 mW at 80 MHz
P_SLEEP_MW = 0.015                     # 15 uW = 0.015 mW
WINDOW_S = 1.0
DEFAULT_ODR_HZ = 120.0

# Illustrative placeholders used ONLY when --demo is passed explicitly.
DEMO_ESTIMATES = {
    "f_odr": 120.0,
    "cyc_algoA_mean": 480.0,
    "cyc_algoB_mean": 620.0,
    "t_spi": 28.0,
    "t_map": 1.2,
    "t_fmt": 1.5,
    "t_tx_block": 1740.0,
    "t_tx_dma": 4.5,
    "isr_cyc_s_block": 18000.0,
    "isr_cyc_s_dma": 62000.0,
    "t_wake": 0.65,
}


def load_measurements(path):
    """Parse key -> float value entries from the Markdown table in measurements.md."""
    data = {}
    if not os.path.exists(path):
        return data

    with open(path, "r", encoding="utf-8") as f:
        for raw_line in f:
            line = raw_line.strip()
            if not line.startswith("|"):
                continue
            cols = [c.strip() for c in line.strip("|").split("|")]
            if len(cols) < 2 or cols[0] in ("key", "---") or set(cols[0]) == {"-"}:
                continue
            key = cols[0]
            try:
                data[key] = float(cols[1])
            except ValueError:
                continue
    return data


def compute_window(algo_cyc, t_spi_us, t_map_us, t_fmt_us, t_tx_us, isr_cyc_per_s, odr_hz):
    """Compute View 1 active/sleep times and energies over one 1 s window."""
    t_algo_us = algo_cyc / CPU_FREQ_MHZ
    t_sample_us = t_spi_us + t_algo_us + t_map_us + t_fmt_us + t_tx_us
    t_isr_s = isr_cyc_per_s / (CPU_FREQ_MHZ * 1e6)

    t_act_s = odr_hz * (t_sample_us * 1e-6) + t_isr_s
    t_sleep_s = max(0.0, WINDOW_S - t_act_s)

    e_act_mj = P_ACTIVE_MW * t_act_s
    e_sleep_mj = P_SLEEP_MW * t_sleep_s
    e_total_mj = e_act_mj + e_sleep_mj

    e_algo_mj = P_ACTIVE_MW * (odr_hz * t_algo_us * 1e-6)
    algo_share_pct = (100.0 * e_algo_mj / e_act_mj) if e_act_mj > 0 else 0.0

    return {
        "t_algo_us": t_algo_us,
        "t_act_ms": t_act_s * 1e3,
        "active_pct": 100.0 * t_act_s / WINDOW_S,
        "e_act_mj": e_act_mj,
        "e_sleep_mj": e_sleep_mj,
        "e_total_mj": e_total_mj,
        "e_algo_mj": e_algo_mj,
        "algo_share_pct": algo_share_pct,
    }


def save_energy_plot(rows, save_path):
    """Generate a two-panel figure comparing active energy across modes (Blocking vs DMA)."""
    labels = [r[0] for r in rows]
    e_act = [r[1]["e_act_mj"] for r in rows]
    e_sleep = [r[1]["e_sleep_mj"] for r in rows]
    t_act = [r[1]["t_act_ms"] for r in rows]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(9.5, 4.0))
    x = np.arange(len(labels))

    ax1.bar(x, t_act, color=["#d95f02", "#e7298a", "#1b9e77", "#7570b3"][: len(labels)])
    ax1.set_xticks(x)
    ax1.set_xticklabels(labels, rotation=15, ha="right")
    ax1.set_ylabel("Active CPU time per 1 s window [ms]")
    ax1.set_title("CPU Active Time (120 samples/s)")
    ax1.grid(True, axis="y", alpha=0.3)
    for idx, val in enumerate(t_act):
        ax1.text(idx, val, f"{val:.2f} ms", ha="center", va="bottom", fontsize=8)

    ax2.bar(x, e_act, label="Active (40 mW)", color="#2b8cbe")
    ax2.bar(x, e_sleep, bottom=e_act, label="Sleep (15 uW)", color="#a6bddb")
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, rotation=15, ha="right")
    ax2.set_ylabel("Energy per 1 s window [mJ]")
    ax2.set_title("Energy per 1 s Window (Brief Model)")
    ax2.legend()
    ax2.grid(True, axis="y", alpha=0.3)
    for idx, (ea, es) in enumerate(zip(e_act, e_sleep)):
        ax2.text(idx, ea + es, f"{ea + es:.3f} mJ", ha="center", va="bottom", fontsize=8)

    fig.tight_layout()
    out_dir = os.path.dirname(save_path)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    fig.savefig(save_path, dpi=150)
    print(f"\nSaved energy plot to {save_path}")


def main():
    """Load measurements, print View 1 and View 2 tables, and optionally save a plot."""
    default_meas = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "..", "docs", "measurements.md")
    )
    parser = argparse.ArgumentParser(description="Compute Virtual Laser Pointer energy tables.")
    parser.add_argument("--measurements", default=default_meas, help="Path to docs/measurements.md")
    parser.add_argument("--plot", help="Optional path to save the energy breakdown bar chart")
    parser.add_argument(
        "--demo",
        action="store_true",
        help="Run with clearly labeled illustrative estimates (NOT measured data)",
    )
    args = parser.parse_args()

    if args.demo:
        print("!!! DEMO MODE: ILLUSTRATIVE ESTIMATES ONLY (NOT MEASURED) !!!\n")
        m = dict(DEMO_ESTIMATES)
    else:
        m = load_measurements(args.measurements)
        if not m:
            print(f"No numeric entries found in {args.measurements}.")
            print("Log your measured P1/P2 rows into docs/measurements.md first,")
            print("or pass --demo to preview the table format with estimates.")
            return 1

    odr = m.get("f_odr", DEFAULT_ODR_HZ)
    required_common = ("cyc_algoA_mean", "cyc_algoB_mean", "t_spi", "t_map", "t_fmt")
    missing_common = [k for k in required_common if k not in m]
    if missing_common:
        print(f"Missing required keys in {args.measurements}: {', '.join(missing_common)}")
        return 1

    modes = []
    if "t_tx_block" in m:
        modes.append(("Blocking", m["t_tx_block"], m.get("isr_cyc_s_block", 0.0)))
    if "t_tx_dma" in m:
        modes.append(("DMA", m["t_tx_dma"], m.get("isr_cyc_s_dma", 0.0)))

    if not modes:
        print("Need at least one of 't_tx_block' or 't_tx_dma' in measurements.md.")
        return 1

    print(f"=== View 1: 1 s Pointing Window ({odr:.2f} samples/s, 80 MHz, 40 mW / 15 uW) ===")
    header = (
        f"{'Config':<14} {'t_act [ms]':>10} {'Active %':>9} "
        f"{'E_act [mJ]':>11} {'E_slp [mJ]':>11} {'E_win [mJ]':>11} {'Algo % of E_act':>16}"
    )
    print(header)
    print("-" * len(header))

    results = []
    by_name = {}
    for tx_label, t_tx_us, isr_cyc in modes:
        for algo_label, cyc_key in (("Algo A", "cyc_algoA_mean"), ("Algo B", "cyc_algoB_mean")):
            name = f"{algo_label} / {tx_label}"
            r = compute_window(
                algo_cyc=m[cyc_key],
                t_spi_us=m["t_spi"],
                t_map_us=m["t_map"],
                t_fmt_us=m["t_fmt"],
                t_tx_us=t_tx_us,
                isr_cyc_per_s=isr_cyc,
                odr_hz=odr,
            )
            results.append((name, r))
            by_name[name] = r
            print(
                f"{name:<14} {r['t_act_ms']:>10.3f} {r['active_pct']:>8.2f}% "
                f"{r['e_act_mj']:>11.4f} {r['e_sleep_mj']:>11.4f} "
                f"{r['e_total_mj']:>11.4f} {r['algo_share_pct']:>15.2f}%"
            )

    if "Algo B / Blocking" in by_name and "Algo B / DMA" in by_name:
        ratio = by_name["Algo B / Blocking"]["e_act_mj"] / by_name["Algo B / DMA"]["e_act_mj"]
        print(f"\nDMA active-energy reduction factor (Algo B): {ratio:.1f}x")

    # View 2: 60 s usage scenario (40 s pointing + 5 s idle timeout + 15 s Stop 2)
    if "Algo B / DMA" in by_name:
        r_dma = by_name["Algo B / DMA"]
        t_wake_ms = m.get("t_wake", 0.0)
        e_wake_mj = P_ACTIVE_MW * (t_wake_ms * 1e-3)
        e_no_stop2 = 60.0 * r_dma["e_total_mj"]
        e_with_stop2 = 45.0 * r_dma["e_total_mj"] + e_wake_mj + 15.0 * P_SLEEP_MW
        saved_mj = e_no_stop2 - e_with_stop2
        saved_pct = 100.0 * saved_mj / e_no_stop2 if e_no_stop2 > 0 else 0.0

        print("\n=== View 2: 60 s Scenario (40 s pointing + 5 s timeout + 15 s Stop 2, Algo B DMA) ===")
        print(f"Without Stop 2 (60 s active):  {e_no_stop2:.4f} mJ")
        print(f"With Stop 2 (45 s + wake + 15 s Stop 2, t_wake={t_wake_ms:.3f} ms): {e_with_stop2:.4f} mJ")
        print(f"Energy saved under model:      {saved_mj:.4f} mJ ({saved_pct:.1f}%)")

    if args.plot:
        save_energy_plot(results, args.plot)
    return 0


if __name__ == "__main__":
    sys.exit(main())
