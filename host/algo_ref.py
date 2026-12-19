"""Independent float64 NumPy reference implementations of Algorithms A and B.

Written directly from the physical equations in BLUEPRINT.md (D3, D4, D6, D7)
rather than translated line-by-line from the C firmware, so comparing this
module against the host-compiled C algorithm files (tests/replay.c) provides a
genuine cross-check against sign errors, unit mix-ups, and numerical bugs.

Provides:
  - raw_to_physical(): converts raw 16-bit LSB arrays to gyro [dps] and accel [g]
  - run_algo_a():      accelerometer tilt + exponential moving average
  - run_algo_b():      gyro + accel complementary filter with integrated gyro yaw
  - map_angles():      linear angle-to-screen coordinate conversion with clamping
  - calibrate_gyro():  mean/std bias check matching the 1 s boot calibration
"""

import numpy as np

# Hardware scale factors for +-4 g accel and +-500 dps gyro (D14)
ACC_G_PER_LSB = 0.000122
GYRO_DPS_PER_LSB = 0.0175

# Default firmware parameters from Application/config.h
DEFAULT_ODR_HZ = 120.0
DEFAULT_TILT_TAU_S = 0.08
DEFAULT_CF_TAU_S = 0.40
DEFAULT_MAP_RANGE = 1000
DEFAULT_FULL_H_DEG = 20.0
DEFAULT_FULL_V_DEG = 12.0


def raw_to_physical(gyro_lsb, acc_lsb, bias_dps=(0.0, 0.0, 0.0)):
    """Convert (N, 3) raw LSB arrays into bias-corrected gyro [dps] and accel [g]."""
    bias = np.asarray(bias_dps, dtype=np.float64).reshape(1, 3)
    g_dps = np.asarray(gyro_lsb, dtype=np.float64) * GYRO_DPS_PER_LSB - bias
    a_g = np.asarray(acc_lsb, dtype=np.float64) * ACC_G_PER_LSB
    return g_dps, a_g


def accel_tilt_deg(a_g):
    """Compute instantaneous roll and pitch [deg] from (N, 3) specific force [g].

    Uses four-quadrant arctan2 in the right-handed sensor frame (+Z up at rest):
        roll  = atan2(ay, az)
        pitch = atan2(-ax, sqrt(ay^2 + az^2))
    """
    ax = a_g[:, 0]
    ay = a_g[:, 1]
    az = a_g[:, 2]
    roll = np.degrees(np.arctan2(ay, az))
    pitch = np.degrees(np.arctan2(-ax, np.hypot(ay, az)))
    return roll, pitch


def run_algo_a(a_g, odr_hz=DEFAULT_ODR_HZ, tau_s=DEFAULT_TILT_TAU_S):
    """Run Algorithm A (accel tilt + first-order EMA) over (N, 3) accel samples [g].

    Anchors the EMA state to the first sample's tilt angle so there is no
    startup transient. Returns (roll_deg, pitch_deg) as float64 arrays.
    """
    roll_acc, pitch_acc = accel_tilt_deg(a_g)
    n = len(roll_acc)
    if n == 0:
        return np.empty(0), np.empty(0)

    dt = 1.0 / odr_hz
    beta = dt / (tau_s + dt)

    roll = np.empty(n, dtype=np.float64)
    pitch = np.empty(n, dtype=np.float64)
    roll[0] = roll_acc[0]
    pitch[0] = pitch_acc[0]

    for k in range(1, n):
        roll[k] = roll[k - 1] + beta * (roll_acc[k] - roll[k - 1])
        pitch[k] = pitch[k - 1] + beta * (pitch_acc[k] - pitch[k - 1])

    return roll, pitch


def run_algo_b(g_dps, a_g, odr_hz=DEFAULT_ODR_HZ, tau_s=DEFAULT_CF_TAU_S):
    """Run Algorithm B (complementary filter + gyro yaw) over (N, 3) samples.

    Anchors roll and pitch to the first accelerometer sample and starts yaw at
    0 deg. Returns (roll_deg, pitch_deg, yaw_deg) as float64 arrays.
    """
    roll_acc, pitch_acc = accel_tilt_deg(a_g)
    n = len(roll_acc)
    if n == 0:
        return np.empty(0), np.empty(0), np.empty(0)

    dt = 1.0 / odr_hz
    alpha = tau_s / (tau_s + dt)

    roll = np.empty(n, dtype=np.float64)
    pitch = np.empty(n, dtype=np.float64)
    yaw = np.empty(n, dtype=np.float64)

    roll[0] = roll_acc[0]
    pitch[0] = pitch_acc[0]
    yaw[0] = 0.0

    for k in range(1, n):
        roll[k] = alpha * (roll[k - 1] + g_dps[k, 0] * dt) + (1.0 - alpha) * roll_acc[k]
        pitch[k] = alpha * (pitch[k - 1] + g_dps[k, 1] * dt) + (1.0 - alpha) * pitch_acc[k]
        yaw[k] = yaw[k - 1] + g_dps[k, 2] * dt

    return roll, pitch, yaw


def map_angles(h_deg, v_deg, h0=0.0, v0=0.0,
               full_h_deg=DEFAULT_FULL_H_DEG, full_v_deg=DEFAULT_FULL_V_DEG,
               sign_h=1, sign_v=1, coord_range=DEFAULT_MAP_RANGE):
    """Map horizontal and vertical angles [deg] to clipped [-coord_range, +coord_range]."""
    gain_h = sign_h * (coord_range / full_h_deg)
    gain_v = sign_v * (coord_range / full_v_deg)
    x = np.clip(gain_h * (np.asarray(h_deg) - h0), -coord_range, coord_range)
    y = np.clip(gain_v * (np.asarray(v_deg) - v0), -coord_range, coord_range)
    return x, y


def calibrate_gyro(g_dps, max_std_dps=0.25):
    """Compute per-axis gyro bias [dps], sample std (ddof=1), and pass/fail flag."""
    g = np.asarray(g_dps, dtype=np.float64)
    bias = np.mean(g, axis=0)
    std = np.std(g, axis=0, ddof=1)
    ok = bool(np.all(std <= max_std_dps))
    return bias, std, ok
