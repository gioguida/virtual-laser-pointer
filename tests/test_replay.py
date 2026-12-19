"""Automated host verification suite comparing the STM32 C code to algo_ref.py.

Builds tests/replay.c against the actual firmware algorithm C files with strict
C99 flags (-Wall -Wextra -Werror), then runs four verification layers:
  1. C unit tests for mapping.c (gains, signs, recentering, overflow clamping)
     and calib.c (Welford bias/std estimation and motion rejection).
  2. Synthetic static tilts (-30 deg to +30 deg) verifying analytical ground
     truth for roll and pitch (catches sign errors, swapped axes, rad/deg bugs).
  3. Synthetic dynamic test (step tilt + yaw turn + sideways linear acceleration
     burst) verifying C vs. Python agreement AND Algorithm B's linear-accel
     rejection over Algorithm A.
  4. Real STM32 log replay on host/logs/still_60s.csv (when present), checking
     max absolute error < 1e-3 deg for roll/pitch and < 1e-2 deg for yaw.

Usage:
    cd host && uv run ../tests/test_replay.py
"""

import os
import subprocess
import sys

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(TESTS_DIR)
APP_DIR = os.path.join(REPO_ROOT, "firmware", "LaserPointer", "Application")
HOST_DIR = os.path.join(REPO_ROOT, "host")
sys.path.insert(0, HOST_DIR)

import algo_ref  # noqa: E402

REPLAY_BIN = os.path.join(TESTS_DIR, "replay.exe" if os.name == "nt" else "replay")


def build_replay():
    """Compile tests/replay.c and the four pure C99 firmware algorithm files."""
    srcs = [
        os.path.join(TESTS_DIR, "replay.c"),
        os.path.join(APP_DIR, "tilt.c"),
        os.path.join(APP_DIR, "compfilter.c"),
        os.path.join(APP_DIR, "mapping.c"),
        os.path.join(APP_DIR, "calib.c"),
    ]
    cmd = [
        "gcc",
        "-std=c99",
        "-O2",
        "-Wall",
        "-Wextra",
        "-Werror",
        f"-I{APP_DIR}",
        *srcs,
        "-lm",
        "-o",
        REPLAY_BIN,
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"Host C build failed:\n{res.stderr}")


def run_c_replay(gyro_lsb, acc_lsb, bias_dps=(0.0, 0.0, 0.0)):
    """Pipe (N, 3) raw LSB arrays through the C replay binary and return (N, 5) floats."""
    lines_in = [
        f"{int(g[0])},{int(g[1])},{int(g[2])},{int(a[0])},{int(a[1])},{int(a[2])}"
        for g, a in zip(gyro_lsb, acc_lsb)
    ]
    payload = "\n".join(lines_in) + "\n"
    cmd = [REPLAY_BIN, f"{bias_dps[0]:.8f}", f"{bias_dps[1]:.8f}", f"{bias_dps[2]:.8f}"]
    res = subprocess.run(cmd, input=payload, capture_output=True, text=True, check=True)
    rows = [
        [float(v) for v in line.split(",")]
        for line in res.stdout.strip().splitlines()
        if line.strip()
    ]
    return np.asarray(rows, dtype=np.float64)


def run_c_unit_tests():
    """Run mapping.c and calib.c C unit tests built into replay."""
    res = subprocess.run([REPLAY_BIN, "--unit-tests"], capture_output=True, text=True)
    if res.returncode != 0 or "UNIT_TESTS_OK" not in res.stdout:
        raise AssertionError(f"C unit tests failed:\n{res.stdout}\n{res.stderr}")
    print("[PASS] C unit tests (mapping.c + calib.c)")


def test_synthetic_static_tilts():
    """Verify exact roll and pitch recovery for known static tilts in [-30, +30] deg."""
    one_g_lsb = 1.0 / algo_ref.ACC_G_PER_LSB
    angles_deg = [-30.0, -15.0, 0.0, 15.0, 30.0]

    for deg in angles_deg:
        rad = np.radians(deg)
        # Pure pitch rotation by +deg about +Y -> a = (-sin(deg), 0, cos(deg)) g
        acc_pitch = np.tile(
            np.round([-np.sin(rad) * one_g_lsb, 0.0, np.cos(rad) * one_g_lsb]).astype(int),
            (5, 1),
        )
        # Pure roll rotation by +deg about +X -> a = (0, sin(deg), cos(deg)) g
        acc_roll = np.tile(
            np.round([0.0, np.sin(rad) * one_g_lsb, np.cos(rad) * one_g_lsb]).astype(int),
            (5, 1),
        )
        zeros = np.zeros((5, 3), dtype=int)

        out_p = run_c_replay(zeros, acc_pitch)
        out_r = run_c_replay(zeros, acc_roll)

        assert abs(out_p[-1, 1] - deg) < 0.05, f"Pitch A mismatch at {deg}: {out_p[-1, 1]}"
        assert abs(out_p[-1, 3] - deg) < 0.05, f"Pitch B mismatch at {deg}: {out_p[-1, 3]}"
        assert abs(out_r[-1, 0] - deg) < 0.05, f"Roll A mismatch at {deg}: {out_r[-1, 0]}"
        assert abs(out_r[-1, 2] - deg) < 0.05, f"Roll B mismatch at {deg}: {out_r[-1, 2]}"

    print("[PASS] Synthetic static tilts (-30..+30 deg roll & pitch)")


def test_synthetic_dynamic():
    """Compare C vs. Python on a combined step-tilt, yaw-turn, and sideways-slide signal."""
    odr = int(algo_ref.DEFAULT_ODR_HZ)
    n = 3 * odr  # 3 seconds
    one_g = 1.0 / algo_ref.ACC_G_PER_LSB
    gyro_lsb = np.zeros((n, 3), dtype=int)
    acc_lsb = np.zeros((n, 3), dtype=int)
    acc_lsb[:, 2] = int(round(one_g))

    # 0.5 s .. 1.0 s: steady +40 deg/s yaw rotation (total +20 deg yaw)
    yaw_rate_lsb = int(round(40.0 / algo_ref.GYRO_DPS_PER_LSB))
    gyro_lsb[60:120, 2] = yaw_rate_lsb

    # 1.5 s .. 1.7 s: pure sideways linear acceleration (+0.5 g on Y, zero gyro)
    acc_lsb[180:204, 1] = int(round(0.5 * one_g))

    # 2.0 s .. 3.0 s: static +15 deg pitch tilt
    rad = np.radians(15.0)
    acc_lsb[240:, 0] = int(round(-np.sin(rad) * one_g))
    acc_lsb[240:, 2] = int(round(np.cos(rad) * one_g))

    bias = (0.12, -0.08, 0.05)
    c_out = run_c_replay(gyro_lsb, acc_lsb, bias_dps=bias)
    g_dps, a_g = algo_ref.raw_to_physical(gyro_lsb, acc_lsb, bias_dps=bias)
    ra, pa = algo_ref.run_algo_a(a_g)
    rb, pb, yb = algo_ref.run_algo_b(g_dps, a_g)
    py_out = np.column_stack([ra, pa, rb, pb, yb])

    diff = np.max(np.abs(c_out - py_out), axis=0)
    assert np.all(diff[:4] < 1e-3), f"Dynamic roll/pitch diff too large: {diff[:4]}"
    assert diff[4] < 1e-2, f"Dynamic yaw diff too large: {diff[4]}"

    # Physical sanity check: during the 0.2 s sideways slide, Algorithm B must
    # reject the false roll disturbance much better than Algorithm A.
    peak_slide_a = np.max(np.abs(c_out[180:204, 0]))
    peak_slide_b = np.max(np.abs(c_out[180:204, 2]))
    assert peak_slide_b < 0.5 * peak_slide_a, (
        f"Expected B ({peak_slide_b:.2f} deg) << A ({peak_slide_a:.2f} deg) during slide"
    )
    print(
        f"[PASS] Synthetic dynamic replay "
        f"(max rp diff={np.max(diff[:4]):.2e} deg, yaw diff={diff[4]:.2e} deg; "
        f"slide peak A={peak_slide_a:.2f} deg vs B={peak_slide_b:.2f} deg)"
    )


def test_real_log():
    """Replay host/logs/still_60s.csv through C and Python and verify agreement."""
    log_path = os.path.join(HOST_DIR, "logs", "still_60s.csv")
    if not os.path.exists(log_path):
        print("[SKIP] Real log replay (host/logs/still_60s.csv not found)")
        return

    gyro_list, acc_list = [], []
    with open(log_path, "r", encoding="ascii") as f:
        for line in f:
            parts = line.strip().split(",")
            if len(parts) < 9 or parts[1] != "R":
                continue
            try:
                gyro_list.append([int(parts[3]), int(parts[4]), int(parts[5])])
                acc_list.append([int(parts[6]), int(parts[7]), int(parts[8])])
            except ValueError:
                continue

    gyro_lsb = np.asarray(gyro_list, dtype=int)
    acc_lsb = np.asarray(acc_list, dtype=int)
    bias = (0.1, -0.2, 0.05)

    c_out = run_c_replay(gyro_lsb, acc_lsb, bias_dps=bias)
    g_dps, a_g = algo_ref.raw_to_physical(gyro_lsb, acc_lsb, bias_dps=bias)
    ra, pa = algo_ref.run_algo_a(a_g)
    rb, pb, yb = algo_ref.run_algo_b(g_dps, a_g)
    py_out = np.column_stack([ra, pa, rb, pb, yb])

    diff = np.max(np.abs(c_out - py_out), axis=0)
    assert np.all(diff[:4] < 1e-3), f"Real log roll/pitch diff too large: {diff[:4]}"
    assert diff[4] < 1e-2, f"Real log yaw diff too large: {diff[4]}"
    print(
        f"[PASS] Real log replay ({len(gyro_lsb)} samples from still_60s.csv: "
        f"max rp diff={np.max(diff[:4]):.2e} deg, yaw diff={diff[4]:.2e} deg)"
    )


def main():
    build_replay()
    run_c_unit_tests()
    test_synthetic_static_tilts()
    test_synthetic_dynamic()
    test_real_log()
    print("\nAll host algorithm tests passed.")


if __name__ == "__main__":
    main()
