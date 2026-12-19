"""Validation and threshold-tuning analysis suite for tests V1--V8 (Part 9).

Provides a single CLI with subcommands matching every validation test in
BLUEPRINT.md §5 and Implementation Handout Part 9, sharing one CSV parser and
one clean plotting style so all report metrics and figures are reproducible:

  - thresholds: derive CALIB_MAX_STD_DPS and IDLE_GYRO_DPS from V1 & V2 logs
  - v1 / v2:    static noise or hand-held jitter (std of x, y in % of screen)
  - v3:         known-angle static accuracy error [deg] for A and B
  - v4:         step-tilt 90% rise time [ms] anchored on raw gyro onset
  - v5:         120 s yaw drift [deg/min], calibrated vs. uncalibrated replay
  - v6:         sideways linear-acceleration peak false angle [deg], A vs. B
  - v7:         3-way correctness check: STM32 R-lines vs. C replay vs. Python
  - v8:         link integrity: stream lines, lost samples, drops, rate [Hz]

Usage examples (from host/):
    uv run analysis/validate.py thresholds logs/v1_table.csv logs/v2_hand.csv
    uv run analysis/validate.py v1 logs/v1_table.csv --save ../docs/figures/v1.png
    uv run analysis/validate.py v5 logs/v5_drift.csv --save ../docs/figures/v5_drift.png
    uv run analysis/validate.py v6 logs/v6_slide.csv --save ../docs/figures/v6_slide.png
    uv run analysis/validate.py v7 logs/v1_table.csv logs/v6_slide.csv
    uv run analysis/validate.py v8 logs/v8_10min.csv
"""

import argparse
import os
import subprocess
import sys

import matplotlib.pyplot as plt
import numpy as np

ANALYSIS_DIR = os.path.dirname(os.path.abspath(__file__))
HOST_DIR = os.path.dirname(ANALYSIS_DIR)
REPO_ROOT = os.path.dirname(HOST_DIR)
TESTS_DIR = os.path.join(REPO_ROOT, "tests")
sys.path.insert(0, HOST_DIR)

import algo_ref  # noqa: E402
from serial_link import seq_gap  # noqa: E402

REPLAY_BIN = os.path.join(TESTS_DIR, "replay.exe" if os.name == "nt" else "replay")


def load_log(path):
    """Parse a logger.py CSV file into a dict of stream arrays and metadata.

    Handles both P-lines and extended R-lines (with or without the 5 on-board
    angle columns), and extracts the latest I,bias,<bx>,<by>,<bz> [mdps] line.
    """
    r_t, r_seq, r_gyro, r_acc, r_ang = [], [], [], [], []
    p_t, p_seq, p_xy, p_flags = [], [], [], []
    bias_dps = None
    stats = {}

    with open(path, "r", encoding="ascii") as f:
        for raw in f:
            parts = raw.strip().split(",")
            if len(parts) < 2:
                continue
            try:
                t_host = float(parts[0])
            except ValueError:
                continue
            kind = parts[1]

            if kind == "I" and len(parts) >= 6 and parts[2] == "bias":
                try:
                    bias_dps = np.array(
                        [int(parts[3]), int(parts[4]), int(parts[5])], dtype=np.float64
                    ) / 1000.0
                except ValueError:
                    pass
            elif kind == "S" and len(parts) >= 4:
                stats[parts[2]] = parts[3:]
            elif kind == "R" and len(parts) >= 9:
                try:
                    r_t.append(t_host)
                    r_seq.append(int(parts[2]))
                    r_gyro.append([int(parts[3]), int(parts[4]), int(parts[5])])
                    r_acc.append([int(parts[6]), int(parts[7]), int(parts[8])])
                    if len(parts) >= 14:
                        r_ang.append([int(parts[i]) / 100.0 for i in range(9, 14)])
                except ValueError:
                    continue
            elif kind == "P" and len(parts) >= 6:
                try:
                    p_t.append(t_host)
                    p_seq.append(int(parts[2]))
                    p_xy.append([int(parts[3]), int(parts[4])])
                    p_flags.append(int(parts[5]))
                except ValueError:
                    continue

    out = {
        "bias_dps": bias_dps if bias_dps is not None else np.zeros(3, dtype=np.float64),
        "has_bias": bias_dps is not None,
        "stats": stats,
        "r_t": np.asarray(r_t, dtype=np.float64),
        "r_seq": np.asarray(r_seq, dtype=np.int64),
        "r_gyro": np.asarray(r_gyro, dtype=np.int64),
        "r_acc": np.asarray(r_acc, dtype=np.int64),
        "r_ang": np.asarray(r_ang, dtype=np.float64) if len(r_ang) == len(r_t) and len(r_t) > 0 else None,
        "p_t": np.asarray(p_t, dtype=np.float64),
        "p_seq": np.asarray(p_seq, dtype=np.int64),
        "p_xy": np.asarray(p_xy, dtype=np.int64),
        "p_flags": np.asarray(p_flags, dtype=np.int64),
    }
    if len(out["r_t"]) > 0:
        out["r_t"] = out["r_t"] - out["r_t"][0]
    if len(out["p_t"]) > 0:
        out["p_t"] = out["p_t"] - out["p_t"][0]
    return out


def replay_angles(log, bias_override=None):
    """Return (rollA, pitchA, rollB, pitchB, yawB) from board R-lines or Python replay."""
    if log["r_ang"] is not None and bias_override is None:
        a = log["r_ang"]
        return a[:, 0], a[:, 1], a[:, 2], a[:, 3], a[:, 4]

    bias = log["bias_dps"] if bias_override is None else bias_override
    g_dps, a_g = algo_ref.raw_to_physical(log["r_gyro"], log["r_acc"], bias_dps=bias)
    ra, pa = algo_ref.run_algo_a(a_g)
    rb, pb, yb = algo_ref.run_algo_b(g_dps, a_g)
    return ra, pa, rb, pb, yb


def save_or_show(fig, save_path):
    """Save figure to save_path (creating parent folders) or show interactively."""
    fig.tight_layout()
    if save_path:
        out_dir = os.path.dirname(save_path)
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        fig.savefig(save_path, dpi=150)
        print(f"Saved figure to {save_path}")
        plt.close(fig)
    else:
        plt.show()


def cmd_thresholds(args):
    """Compute recommended CALIB_MAX_STD_DPS and IDLE_GYRO_DPS from V1 & V2 logs (R9)."""
    table = load_log(args.table_log)
    hand = load_log(args.hand_log)
    if len(table["r_t"]) == 0 or len(hand["r_t"]) == 0:
        raise RuntimeError("Both table and hand-held logs must contain R lines (log mode).")

    g_tab, _ = algo_ref.raw_to_physical(table["r_gyro"], table["r_acc"], table["bias_dps"])
    g_hnd, _ = algo_ref.raw_to_physical(hand["r_gyro"], hand["r_acc"], hand["bias_dps"])

    tab_std = np.std(g_tab, axis=0, ddof=1)
    tab_peak = np.max(np.abs(g_tab), axis=1)
    hnd_peak = np.max(np.abs(g_hnd), axis=1)

    rec_calib_std = 5.0 * float(np.max(tab_std))
    p99_tab = float(np.percentile(tab_peak, 99.5))
    p10_hnd = float(np.percentile(hnd_peak, 10.0))
    rec_idle = 0.5 * (p99_tab + p10_hnd) if p10_hnd > p99_tab else max(1.0, 2.0 * p99_tab)

    print("=== Data-Driven Threshold Recommendations (R9) ===")
    print(f"Table gyro std [dps]:          {np.round(tab_std, 4)}  (max={np.max(tab_std):.4f})")
    print(f"Recommended CALIB_MAX_STD_DPS: {rec_calib_std:.3f} dps  (~5x static std)")
    print(f"Table  max|w| 99.5th pct:      {p99_tab:.3f} dps")
    print(f"Hand   max|w| 10th / 50th pct: {p10_hnd:.3f} / {np.median(hnd_peak):.3f} dps")
    print(f"Recommended IDLE_GYRO_DPS:     {rec_idle:.2f} dps")


def cmd_jitter(args, label):
    """V1 (static noise) or V2 (hand-held jitter): std of x, y in % of full screen."""
    log = load_log(args.logfile)
    if len(log["r_t"]) == 0:
        raise RuntimeError("V1/V2 require a log-mode CSV with R lines.")

    t = log["r_t"]
    ra, pa, rb, pb, yb = replay_angles(log)

    # Convert angles to normalized [-1000, +1000] units using config.h gains (D6).
    xa, ya = algo_ref.map_angles(ra, pa, h0=np.mean(ra), v0=np.mean(pa))
    xb, yb_scr = algo_ref.map_angles(yb, pb, h0=np.mean(yb), v0=np.mean(pb))

    # Detrend yaw over the window for V1/V2 jitter so pure noise isn't masked by drift.
    xb_detrend = xb - np.polyval(np.polyfit(t, xb, 1), t) if len(t) > 2 else xb

    # Full screen spans [-1000, +1000] = 2000 units.
    to_pct = 100.0 / 2000.0
    print(f"=== {label}: {os.path.basename(args.logfile)} ({len(t)} samples, {t[-1]:.1f} s) ===")
    print(f"Algo A  std_x = {np.std(xa)*to_pct:.4f}% screen,  std_y = {np.std(ya)*to_pct:.4f}% screen")
    print(
        f"Algo B  std_x = {np.std(xb_detrend)*to_pct:.4f}% screen (detrended),  "
        f"std_y = {np.std(yb_scr)*to_pct:.4f}% screen"
    )

    if args.save or args.show:
        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8.5, 5.0))
        ax1.plot(t, xa * to_pct, label="Algo A (roll->X)", linewidth=0.8)
        ax1.plot(t, xb_detrend * to_pct, label="Algo B (yaw->X, detrended)", linewidth=0.8)
        ax1.set_ylabel("Horizontal [% screen]")
        ax1.set_title(f"{label}: Pointer Jitter Comparison")
        ax1.legend()
        ax1.grid(True, alpha=0.3)

        ax2.plot(t, ya * to_pct, label="Algo A (pitch->Y)", linewidth=0.8)
        ax2.plot(t, yb_scr * to_pct, label="Algo B (pitch->Y)", linewidth=0.8)
        ax2.set_xlabel("Time [s]")
        ax2.set_ylabel("Vertical [% screen]")
        ax2.legend()
        ax2.grid(True, alpha=0.3)
        save_or_show(fig, args.save)


def cmd_v3(args):
    """V3 (static angle accuracy): mean angle and error [deg] vs reference angle."""
    log = load_log(args.logfile)
    t = log["r_t"]
    ra, pa, rb, pb, _ = replay_angles(log)

    t0 = args.trim_start
    t1 = t[-1] - args.trim_end if args.trim_end > 0 else t[-1]
    mask = (t >= t0) & (t <= t1)
    if not np.any(mask):
        raise RuntimeError("Trim window left zero samples.")

    sig_a = ra[mask] if args.axis == "roll" else pa[mask]
    sig_b = rb[mask] if args.axis == "roll" else pb[mask]
    mean_a, mean_b = float(np.mean(sig_a)), float(np.mean(sig_b))

    print(f"=== V3 Angle Accuracy ({args.axis}, ref={args.ref:+.2f} deg, {np.sum(mask)} samples) ===")
    print(f"Algo A: mean = {mean_a:+.3f} deg,  error = {mean_a - args.ref:+.3f} deg")
    print(f"Algo B: mean = {mean_b:+.3f} deg,  error = {mean_b - args.ref:+.3f} deg")
    print(f"A - B agreement: {abs(mean_a - mean_b):.4f} deg")


def cmd_v4(args):
    """V4 (responsiveness): 90% step rise time [ms] anchored on raw gyro onset."""
    log = load_log(args.logfile)
    t = log["r_t"]
    g_dps, _ = algo_ref.raw_to_physical(log["r_gyro"], log["r_acc"], log["bias_dps"])
    ra, pa, rb, pb, _ = replay_angles(log)

    axis_idx = 0 if args.axis == "roll" else 1
    ang_a = ra if axis_idx == 0 else pa
    ang_b = rb if axis_idx == 0 else pb
    rate = np.abs(g_dps[:, axis_idx])

    # Detect step onset as the first instant angular rate exceeds gyro_thr.
    above = np.where(rate > args.gyro_thr)[0]
    if len(above) == 0:
        raise RuntimeError(f"No step exceeding {args.gyro_thr} dps found on {args.axis}.")

    i_start = int(above[0])
    base_a = float(np.mean(ang_a[max(0, i_start - 30):max(1, i_start)]))
    base_b = float(np.mean(ang_b[max(0, i_start - 30):max(1, i_start)]))
    final_a = float(np.mean(ang_a[-min(60, len(ang_a)):]))
    final_b = float(np.mean(ang_b[-min(60, len(ang_b)):]))

    def rise_90_ms(sig, base, final):
        step = final - base
        if abs(step) < 1.0:
            return np.nan
        target = base + 0.9 * step
        reached = np.where((sig[i_start:] - target) * np.sign(step) >= 0)[0]
        if len(reached) == 0:
            return np.nan
        return 1000.0 * (t[i_start + int(reached[0])] - t[i_start])

    t90_a = rise_90_ms(ang_a, base_a, final_a)
    t90_b = rise_90_ms(ang_b, base_b, final_b)

    print(f"=== V4 Responsiveness ({args.axis}, onset at t={t[i_start]:.3f} s) ===")
    print(f"Step amplitude: A = {final_a - base_a:+.2f} deg,  B = {final_b - base_b:+.2f} deg")
    print(f"Time to 90%:    A = {t90_a:.1f} ms,  B = {t90_b:.1f} ms")

    if args.save or args.show:
        fig, ax = plt.subplots(figsize=(8.5, 4.2))
        t_rel = (t - t[i_start]) * 1000.0
        win = (t_rel >= -100.0) & (t_rel <= 700.0)
        ax.plot(t_rel[win], ang_a[win] - base_a, label=f"Algo A (t90={t90_a:.0f} ms)", linewidth=1.5)
        ax.plot(t_rel[win], ang_b[win] - base_b, label=f"Algo B (t90={t90_b:.0f} ms)", linewidth=1.5)
        ax.axvline(0.0, color="k", linestyle="--", alpha=0.5, label="Gyro onset (t=0)")
        ax.set_xlabel("Time from motion onset [ms]")
        ax.set_ylabel(f"{args.axis.capitalize()} change [deg]")
        ax.set_title("V4: Step Tilt Response (Algorithm A EMA Lag vs. Algorithm B)")
        ax.legend()
        ax.grid(True, alpha=0.3)
        save_or_show(fig, args.save)


def cmd_v5(args):
    """V5 (yaw drift): fit linear yaw slope [deg/min] with and without bias removal."""
    log = load_log(args.logfile)
    t = log["r_t"]
    if len(t) < 10:
        raise RuntimeError("V5 requires a log-mode CSV with R lines.")

    _, _, _, _, yaw_cal = replay_angles(log, bias_override=log["bias_dps"])
    _, _, _, _, yaw_raw = replay_angles(log, bias_override=np.zeros(3))

    slope_cal = float(np.polyfit(t, yaw_cal, 1)[0]) * 60.0  # deg/min
    slope_raw = float(np.polyfit(t, yaw_raw, 1)[0]) * 60.0  # deg/min
    factor = abs(slope_raw / slope_cal) if abs(slope_cal) > 1e-6 else np.inf

    print(f"=== V5 Yaw Drift ({t[-1]:.1f} s, recorded bias={np.round(log['bias_dps'], 4)} dps) ===")
    print(f"Without bias removal: {slope_raw:+.3f} deg/min")
    print(f"With bias removal:    {slope_cal:+.3f} deg/min  ({factor:.1f}x reduction)")

    if args.save or args.show:
        fig, ax = plt.subplots(figsize=(8.5, 4.2))
        ax.plot(t, yaw_raw, label=f"Uncalibrated ({slope_raw:+.2f} deg/min)", linewidth=1.3)
        ax.plot(t, yaw_cal, label=f"Calibrated ({slope_cal:+.2f} deg/min)", linewidth=1.5)
        ax.set_xlabel("Time [s]")
        ax.set_ylabel("Integrated Yaw [deg]")
        ax.set_title("V5: Stationary Yaw Drift (With vs. Without Boot Calibration)")
        ax.legend()
        ax.grid(True, alpha=0.3)
        save_or_show(fig, args.save)


def cmd_v6(args):
    """V6 (linear-acceleration rejection): peak false angle [deg] during sideways slide."""
    log = load_log(args.logfile)
    t = log["r_t"]
    ra, pa, rb, pb, _ = replay_angles(log)

    sig_a = (ra if args.axis == "roll" else pa)
    sig_b = (rb if args.axis == "roll" else pb)

    # Subtract initial resting baseline so peak reflects pure false excursion.
    base_a = float(np.median(sig_a[:min(60, len(sig_a))]))
    base_b = float(np.median(sig_b[:min(60, len(sig_b))]))
    exc_a = sig_a - base_a
    exc_b = sig_b - base_b

    peak_a = float(np.max(np.abs(exc_a)))
    peak_b = float(np.max(np.abs(exc_b)))
    ratio = peak_a / peak_b if peak_b > 1e-6 else np.inf

    print(f"=== V6 Linear-Acceleration Rejection ({args.axis}, {t[-1]:.1f} s) ===")
    print(f"Algo A peak false angle: {peak_a:.2f} deg")
    print(f"Algo B peak false angle: {peak_b:.2f} deg  ({ratio:.1f}x smaller)")

    if args.save or args.show:
        fig, ax = plt.subplots(figsize=(8.5, 4.2))
        ax.plot(t, exc_a, label=f"Algo A (peak {peak_a:.2f} deg)", linewidth=1.2)
        ax.plot(t, exc_b, label=f"Algo B (peak {peak_b:.2f} deg)", linewidth=1.4)
        ax.set_xlabel("Time [s]")
        ax.set_ylabel(f"False {args.axis} excursion [deg]")
        ax.set_title("V6: Sideways Linear Acceleration Rejection (Algorithm A vs. B)")
        ax.legend()
        ax.grid(True, alpha=0.3)
        save_or_show(fig, args.save)


def cmd_v7(args):
    """V7 (implementation correctness): 3-way check across STM32, host C, and Python."""
    if not os.path.exists(REPLAY_BIN):
        raise RuntimeError(f"Host replay binary not found at {REPLAY_BIN}. Run tests/test_replay.py first.")

    for path in args.logfiles:
        log = load_log(path)
        if len(log["r_t"]) == 0:
            print(f"[SKIP] {path}: no R lines")
            continue

        bias = log["bias_dps"]
        lines_in = [
            f"{int(g[0])},{int(g[1])},{int(g[2])},{int(a[0])},{int(a[1])},{int(a[2])}"
            for g, a in zip(log["r_gyro"], log["r_acc"])
        ]
        res = subprocess.run(
            [REPLAY_BIN, f"{bias[0]:.8f}", f"{bias[1]:.8f}", f"{bias[2]:.8f}"],
            input="\n".join(lines_in) + "\n",
            capture_output=True,
            text=True,
            check=True,
        )
        c_out = np.asarray(
            [[float(v) for v in ln.split(",")] for ln in res.stdout.strip().splitlines()],
            dtype=np.float64,
        )

        g_dps, a_g = algo_ref.raw_to_physical(log["r_gyro"], log["r_acc"], bias_dps=bias)
        ra, pa = algo_ref.run_algo_a(a_g)
        rb, pb, yb = algo_ref.run_algo_b(g_dps, a_g)
        py_out = np.column_stack([ra, pa, rb, pb, yb])

        diff_c_py = np.max(np.abs(c_out - py_out), axis=0)
        print(f"=== V7: {os.path.basename(path)} ({len(c_out)} samples) ===")
        print(
            f"  Host C vs Python max abs diff [deg]: "
            f"rp={np.max(diff_c_py[:4]):.2e}, yaw={diff_c_py[4]:.2e}"
        )
        if log["r_ang"] is not None:
            diff_mcu_c = np.max(np.abs(log["r_ang"] - c_out), axis=0)
            print(
                f"  STM32  vs Host C max abs diff [deg]: "
                f"rp={np.max(diff_mcu_c[:4]):.4f}, yaw={diff_mcu_c[4]:.4f}  (0.01 deg quantization)"
            )
        else:
            print("  STM32 angles not present in this file (Part 3 raw-only R lines).")


def cmd_v8(args):
    """V8 (link integrity): count stream lines, lost samples, drops, and sample rate."""
    log = load_log(args.logfile)
    if len(log["p_t"]) >= len(log["r_t"]):
        t, seq, kind = log["p_t"], log["p_seq"], "P"
    else:
        t, seq, kind = log["r_t"], log["r_seq"], "R"

    if len(t) < 2:
        raise RuntimeError("Not enough stream samples to compute rate.")

    lost = sum(seq_gap(int(seq[i - 1]), int(seq[i])) for i in range(1, len(seq)))
    dur = float(t[-1] - t[0])
    rate = (len(t) - 1) / dur if dur > 0 else 0.0

    print(f"=== V8 Link Integrity: {os.path.basename(args.logfile)} ({kind}-lines) ===")
    print(f"Stream samples: {len(t)}")
    print(f"Duration:       {dur:.2f} s ({dur / 60.0:.2f} min)")
    print(f"Measured rate:  {rate:.3f} Hz")
    print(f"Lost samples:   {lost}")
    if "drops" in log["stats"]:
        print(f"Board S,drops:  {log['stats']['drops'][0]}")
    if "missed" in log["stats"]:
        print(f"Board S,missed: {log['stats']['missed'][0]}")


def main():
    """Dispatch validation subcommands V1--V8 and threshold tuning."""
    parser = argparse.ArgumentParser(description="Virtual Laser Pointer validation analysis (V1-V8).")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_thr = sub.add_parser("thresholds", help="Compute CALIB_MAX_STD_DPS and IDLE_GYRO_DPS")
    p_thr.add_argument("table_log", help="V1 static table CSV log")
    p_thr.add_argument("hand_log", help="V2 hand-held aiming CSV log")

    for name in ("v1", "v2"):
        p = sub.add_parser(name, help=f"Run {name.upper()} jitter analysis")
        p.add_argument("logfile")
        p.add_argument("--save", help="Save plot to path")
        p.add_argument("--show", action="store_true", help="Display plot interactively")

    p_v3 = sub.add_parser("v3", help="Run V3 static angle accuracy")
    p_v3.add_argument("logfile")
    p_v3.add_argument("--ref", type=float, required=True, help="Reference angle [deg]")
    p_v3.add_argument("--axis", choices=("roll", "pitch"), required=True)
    p_v3.add_argument("--trim-start", type=float, default=0.5, help="Seconds to skip at start")
    p_v3.add_argument("--trim-end", type=float, default=0.5, help="Seconds to skip at end")

    p_v4 = sub.add_parser("v4", help="Run V4 step responsiveness")
    p_v4.add_argument("logfile")
    p_v4.add_argument("--axis", choices=("roll", "pitch"), default="pitch")
    p_v4.add_argument("--gyro-thr", type=float, default=15.0, help="Gyro onset threshold [dps]")
    p_v4.add_argument("--save")
    p_v4.add_argument("--show", action="store_true")

    p_v5 = sub.add_parser("v5", help="Run V5 stationary yaw drift")
    p_v5.add_argument("logfile")
    p_v5.add_argument("--save")
    p_v5.add_argument("--show", action="store_true")

    p_v6 = sub.add_parser("v6", help="Run V6 linear acceleration rejection")
    p_v6.add_argument("logfile")
    p_v6.add_argument("--axis", choices=("roll", "pitch"), default="roll")
    p_v6.add_argument("--save")
    p_v6.add_argument("--show", action="store_true")

    p_v7 = sub.add_parser("v7", help="Run V7 3-way implementation correctness check")
    p_v7.add_argument("logfiles", nargs="+")

    p_v8 = sub.add_parser("v8", help="Run V8 link integrity summary")
    p_v8.add_argument("logfile")

    args = parser.parse_args()
    if args.cmd == "thresholds":
        cmd_thresholds(args)
    elif args.cmd == "v1":
        cmd_jitter(args, "V1 Static Noise")
    elif args.cmd == "v2":
        cmd_jitter(args, "V2 Hand-Held Jitter")
    elif args.cmd == "v3":
        cmd_v3(args)
    elif args.cmd == "v4":
        cmd_v4(args)
    elif args.cmd == "v5":
        cmd_v5(args)
    elif args.cmd == "v6":
        cmd_v6(args)
    elif args.cmd == "v7":
        cmd_v7(args)
    elif args.cmd == "v8":
        cmd_v8(args)


if __name__ == "__main__":
    main()
