#!/usr/bin/env python3
"""
Deterministic Simulation vs. Hardware Model & Firmware Discrepancy Analysis
for the 4-DOF (R-3R) ESP32 Robotic Arm.

Compares:
  1. Continuous Float64 ROS 2 URDF kinematics (esp_4dof_arm.urdf / kinematics_core.py)
  2. Hardware FK model with dynamic gripper aperture L3(s4) (hardware_esp32_arm/kinematics.py)
  3. Embedded ESP32 + PCA9685 PWM discretization (esp_code.ino: integer degree
     constraints + Arduino map(angle, 0, 180, 150, 600) integer division)
  4. Nominal documentation dimensions (hardware_esp32_arm/README.md) vs. calibrated links

NOTE: All values are deterministically computed from actual repository constants and
firmware equations. Zero fabricated physical hardware measurements are used.
"""

import math
import os
import random
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)
SRC_PARENT = os.path.dirname(REPO_ROOT)
if not os.path.isdir(os.path.join(REPO_ROOT, "hardware_esp32_arm")) and os.path.isdir(os.path.join(SRC_PARENT, "hardware_esp32_arm")):
    if SRC_PARENT not in sys.path:
        sys.path.append(SRC_PARENT)

from esp_4dof_arm import kinematics_core as kc  # noqa: E402
from hardware_esp32_arm import kinematics as hw  # noqa: E402


SERVO_BOUNDS = [
    (hw.SERVO_LIMITS["s0"]["min"], hw.SERVO_LIMITS["s0"]["max"]),
    (hw.SERVO_LIMITS["s1"]["min"], hw.SERVO_LIMITS["s1"]["max"]),
    (hw.SERVO_LIMITS["s2"]["min"], hw.SERVO_LIMITS["s2"]["max"]),
    (hw.SERVO_LIMITS["s3"]["min"], hw.SERVO_LIMITS["s3"]["max"]),
]

# Nominal reference link lengths documented in hardware_esp32_arm/README.md
NOMINAL_LINKS = {"L0": 0.125, "L1": 0.185, "L2": 0.145}


def nominal_L3(s4):
    """Nominal dynamic gripper length formula from hardware_esp32_arm/README.md (m)."""
    return 0.140 + ((65.0 - s4) / 65.0) * 0.030


def esp_quantize_servo(s_deg, ch_min, ch_max):
    """
    Model embedded esp_code.ino quantization:
      1) Integer degree dispatch / sscanf('%d') + constrain()
      2) Arduino map(angle, 0, 180, 150, 600) integer division -> 12-bit PCA9685 ticks
    Returns (constrained_int_deg, pwm_pulse_ticks, idealized_pwm_deg).
    """
    a_int = int(round(s_deg))
    a_con = max(int(ch_min), min(int(ch_max), a_int))
    pulse = (a_con * (600 - 150)) // 180 + 150
    s_pwm = (pulse - 150) * 180.0 / 450.0
    return a_con, pulse, s_pwm


def fk_3d_custom(s0, s1, s2, s3, s4, L0=kc.L0, L1=kc.L1, L2=kc.L2, L3_override=None):
    """3D FK from servo angles (deg) using specified link lengths (meters)."""
    L3_val = hw.get_L3(s4) if L3_override is None else L3_override
    t0, t1, t2, t3 = kc.servo_to_urdf_joints(s0, s1, s2, s3)
    w = t1 + t2 + t3
    r = L1 * math.cos(t1) + L2 * math.cos(t1 + t2) + L3_val * math.cos(w)
    z = L0 + L1 * math.sin(t1) + L2 * math.sin(t1 + t2) + L3_val * math.sin(w)
    return (r * math.cos(t0), r * math.sin(t0), z)


def euclid_mm(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b))) * 1000.0


def evaluate_benchmark_poses():
    rows = []
    for name in ["HOME", "STAND", "SIT"]:
        p = hw.POSES[name]
        s = (p["s0"], p["s1"], p["s2"], p["s3"])
        s4 = p["gripper"]

        p_urdf = kc.analytic_fk_from_servos(*s)
        p_hw = fk_3d_custom(*s, s4)

        s_pwm = [esp_quantize_servo(val, lo, hi)[2] for val, (lo, hi) in zip(s, SERVO_BOUNDS)]
        p_pwm_closed = fk_3d_custom(*s_pwm, 65.0)
        p_pwm_dyn = fk_3d_custom(*s_pwm, s4)

        p_nom = fk_3d_custom(
            *s,
            s4,
            L0=NOMINAL_LINKS["L0"],
            L1=NOMINAL_LINKS["L1"],
            L2=NOMINAL_LINKS["L2"],
            L3_override=nominal_L3(s4),
        )

        rows.append({
            "name": f"POSE_{name}",
            "servos": (*s, s4),
            "urdf": p_urdf,
            "hw": p_hw,
            "l3_shift_mm": euclid_mm(p_urdf, p_hw),
            "pwm_closed_mm": euclid_mm(p_urdf, p_pwm_closed),
            "total_hw_mm": euclid_mm(p_urdf, p_pwm_dyn),
            "nominal_diff_mm": euclid_mm(p_urdf, p_nom),
        })
    return rows


def evaluate_sine_trajectory():
    """Evaluate 20 Hz sinusoidal sweep from esp_4dof_arm/sine_wave_joint_publisher.py (t=0..20 s)."""
    times, err_int, err_pwm = [], [], []
    for idx in range(401):
        t = idx * 0.05
        s0 = 90.0 + 50.0 * math.sin(0.4 * t)
        s1 = 45.0 + 35.0 * math.sin(0.6 * t)
        s2 = 85.0 + 45.0 * math.cos(0.7 * t)
        s3 = 100.0 + 40.0 * math.sin(0.8 * t)
        s = (s0, s1, s2, s3)

        p_urdf = kc.analytic_fk_from_servos(*s)
        s_int = [max(lo, min(hi, round(val))) for val, (lo, hi) in zip(s, SERVO_BOUNDS)]
        s_pwm = [esp_quantize_servo(val, lo, hi)[2] for val, (lo, hi) in zip(s, SERVO_BOUNDS)]

        times.append(t)
        err_int.append(euclid_mm(p_urdf, kc.analytic_fk_from_servos(*s_int)))
        err_pwm.append(euclid_mm(p_urdf, kc.analytic_fk_from_servos(*s_pwm)))
    return times, err_int, err_pwm


def evaluate_random_workspace(n=500, seed=42):
    rng = random.Random(seed)
    err_pwm, err_nom = [], []
    for _ in range(n):
        s = [rng.uniform(lo, hi) for lo, hi in SERVO_BOUNDS]
        p_urdf = kc.analytic_fk_from_servos(*s)
        s_pwm = [esp_quantize_servo(val, lo, hi)[2] for val, (lo, hi) in zip(s, SERVO_BOUNDS)]
        p_pwm = kc.analytic_fk_from_servos(*s_pwm)
        p_nom = fk_3d_custom(
            *s,
            65.0,
            L0=NOMINAL_LINKS["L0"],
            L1=NOMINAL_LINKS["L1"],
            L2=NOMINAL_LINKS["L2"],
            L3_override=nominal_L3(65.0),
        )
        err_pwm.append(euclid_mm(p_urdf, p_pwm))
        err_nom.append(euclid_mm(p_urdf, p_nom))
    return err_pwm, err_nom


def summarize(vals):
    s = sorted(vals)
    n = len(s)
    mean = sum(s) / n
    rms = math.sqrt(sum(v * v for v in s) / n)
    p95 = s[int(0.95 * (n - 1))]
    med = s[n // 2]
    return {"mean": mean, "rms": rms, "median": med, "p95": p95, "min": s[0], "max": s[-1]}


def save_figure(pose_rows, times, err_int, err_pwm, rand_pwm, rand_nom, out_path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as exc:
        print(f"[WARN] matplotlib unavailable ({exc}); skipping figure generation.")
        return False

    os.makedirs(os.path.dirname(out_path), exist_ok=True)

    fig, axes = plt.subplots(2, 2, figsize=(13.2, 8.8), dpi=200)
    fig.patch.set_facecolor("white")

    fig.suptitle(
        "4-DOF (R-3R) Digital Twin (ROS 2 URDF) vs. Hardware Model & Firmware Discrepancy Analysis",
        fontsize=13.5, fontweight="bold", color="#1E2761", y=0.975,
    )
    fig.text(
        0.5, 0.935,
        "Deterministic Discrepancy Computed Directly from Source Constants "
        "(esp_4dof_arm.urdf, kinematics.py, esp_code.ino) — Zero Fabricated Measurements",
        ha="center", va="center", fontsize=9.2, style="italic", color="#5F6368",
        bbox=dict(boxstyle="round,pad=0.25", fc="#F8F9FA", ec="#DADCE0", lw=0.8),
    )

    # Panel (a): 20 Hz sinusoidal trajectory tracking discrepancy vs time
    ax = axes[0, 0]
    s_pwm = summarize(err_pwm)
    s_int = summarize(err_int)
    ax.plot(times, err_pwm, color="#D93025", lw=1.45, alpha=0.92,
            label=f"Integer + PCA9685 PWM (Mean {s_pwm['mean']:.2f} mm, Max {s_pwm['max']:.2f} mm)")
    ax.plot(times, err_int, color="#1A73E8", lw=1.15, alpha=0.82,
            label=f"Integer-Degree Only (Mean {s_int['mean']:.2f} mm, Max {s_int['max']:.2f} mm)")
    ax.axhline(s_pwm["rms"], color="#D93025", ls="--", lw=1.1, alpha=0.75,
               label=f"PWM Pipeline RMS ({s_pwm['rms']:.2f} mm)")
    ax.set_title("(a) 20 Hz Sinusoidal Trajectory Discretization Error (Closed Jaw L3=0.165 m)",
                 fontsize=10.2, fontweight="bold", color="#1E2761", pad=8)
    ax.set_xlabel("Trajectory Time t (s)", fontsize=9.2)
    ax.set_ylabel("Euclidean TCP Deviation ||p_URDF - p_PWM|| (mm)", fontsize=9.0)
    ax.set_xlim(0, 20)
    ax.set_ylim(0, max(err_pwm) * 1.24)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(loc="upper right", fontsize=7.6, framealpha=0.95)

    # Panel (b): Single-servo quantization sawtooth (80..90 deg)
    ax = axes[0, 1]
    fine_deg = [80.0 + 10.0 * i / 1000.0 for i in range(1001)]
    saw_err = [esp_quantize_servo(d, 0, 180)[2] - d for d in fine_deg]
    ax.plot(fine_deg, saw_err, color="#37474F", lw=1.35, label="esp_code.ino map(round(s), 0, 180, 150, 600) - s")
    ax.axhline(0.0, color="#DADCE0", lw=1.0)
    # Mark even vs odd integer command points
    evens = [80, 82, 84, 86, 88, 90]
    odds = [81, 83, 85, 87, 89]
    ax.scatter(evens, [esp_quantize_servo(d, 0, 180)[2] - d for d in evens],
               color="#137333", s=45, zorder=5, label="Even Integers (0.0° PWM truncation: e.g., 90°, 80°, 110°)")
    ax.scatter(odds, [esp_quantize_servo(d, 0, 180)[2] - d for d in odds],
               color="#E37400", s=45, marker="D", zorder=5, label="Odd Integers (-0.2° PWM truncation: e.g., 25°, 155°)")
    ax.annotate("Integer map() drops odd deg\nby -0.2° (1 tick = 0.4°)", xy=(85.0, -0.2), xytext=(80.4, -0.66),
                fontsize=7.8, fontweight="bold", color="#B06000",
                arrowprops=dict(arrowstyle="->", color="#E37400", lw=1.1),
                bbox=dict(boxstyle="round,pad=0.2", fc="#FFF8E1", ec="#F09300", lw=0.8))
    ax.set_title("(b) Single-Joint Angular Quantization Error (1° Input + 12-bit PWM)",
                 fontsize=10.2, fontweight="bold", color="#1E2761", pad=8)
    ax.set_xlabel("Continuous URDF Angle s (deg)", fontsize=9.2)
    ax.set_ylabel("Angular Error s_PWM - s (deg)", fontsize=9.2)
    ax.set_xlim(79.8, 90.2)
    ax.set_ylim(-0.78, 0.68)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(loc="upper right", fontsize=7.4, framealpha=0.95)

    # Panel (c): Benchmark Poses Grouped Bar Chart
    ax = axes[1, 0]
    labels = [f"{r['name']}\n(s4={r['servos'][4]}°)" for r in pose_rows]
    pwm_vals = [r["pwm_closed_mm"] for r in pose_rows]
    tot_vals = [r["total_hw_mm"] for r in pose_rows]
    nom_vals = [r["nominal_diff_mm"] for r in pose_rows]
    x_idx = [0, 1, 2]
    bw = 0.25

    b1 = ax.bar([x - bw for x in x_idx], pwm_vals, width=bw, color="#1A73E8", label="PWM Quantization (URDF Closed L3=0.165 m)")
    b2 = ax.bar(x_idx, tot_vals, width=bw, color="#E37400", label="PWM + Dynamic Gripper L3(s4) Offset vs. URDF")
    b3 = ax.bar([x + bw for x in x_idx], nom_vals, width=bw, color="#5F6368", label="Nominal README (12.5/18.5/14.5 cm) vs. Calibrated URDF")

    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2.0, h + 0.55, f"{h:.2f}",
                    ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#202124")

    ax.annotate("Open jaw s4=0°\nshifts L3 by -20.0 mm\n(POSE_STAND)", xy=(1.0, 21.09), xytext=(0.12, 23.0),
                fontsize=7.6, fontweight="bold", color="#B06000",
                arrowprops=dict(arrowstyle="->", color="#E37400", lw=1.1),
                bbox=dict(boxstyle="round,pad=0.2", fc="#FFF8E1", ec="#F09300", lw=0.8))

    ax.set_xticks(x_idx)
    ax.set_xticklabels(labels, fontsize=8.8, fontweight="bold")
    ax.set_ylim(0, max(nom_vals) * 1.22)
    ax.set_ylabel("Cartesian TCP Deviation (mm)", fontsize=9.2)
    ax.set_title("(c) Calibrated Benchmark Pose & Gripper Offset Comparison",
                 fontsize=10.2, fontweight="bold", color="#1E2761", pad=8)
    ax.grid(True, axis="y", ls=":", alpha=0.55)
    ax.legend(loc="upper left", fontsize=7.3, framealpha=0.95)

    # Panel (d): 500-Pose Random Continuous Workspace Histogram
    ax = axes[1, 1]
    sp500 = summarize(rand_pwm)
    sn500 = summarize(rand_nom)
    bins = [i * 1.25 for i in range(25)]
    ax.hist(rand_pwm, bins=bins, color="#D93025", alpha=0.72, edgecolor="white",
            label=f"URDF vs. PWM+Int (n=500): Mean {sp500['mean']:.2f}, p95 {sp500['p95']:.2f}, Max {sp500['max']:.2f} mm")
    ax.hist(rand_nom, bins=bins, color="#5F6368", alpha=0.55, edgecolor="white",
            label=f"Nominal README vs. Calibrated (n=500): Mean {sn500['mean']:.2f}, Max {sn500['max']:.2f} mm")
    ax.axvline(sp500["mean"], color="#B31412", ls="--", lw=1.5)
    ax.axvline(sn500["mean"], color="#202124", ls="--", lw=1.5)
    ax.set_title("(d) 500 Continuous Random Poses — Deviation Distribution",
                 fontsize=10.2, fontweight="bold", color="#1E2761", pad=8)
    ax.set_xlabel("Euclidean TCP Deviation (mm)", fontsize=9.2)
    ax.set_ylabel("Pose Count (out of 500)", fontsize=9.2)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(loc="upper right", fontsize=7.4, framealpha=0.95)

    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.905])
    plt.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    return True


def main():
    pose_rows = evaluate_benchmark_poses()
    times, err_int, err_pwm = evaluate_sine_trajectory()
    rand_pwm, rand_nom = evaluate_random_workspace(n=500, seed=42)

    sp_traj = summarize(err_pwm)
    si_traj = summarize(err_int)
    sp_rand = summarize(rand_pwm)
    sn_rand = summarize(rand_nom)

    print("=" * 84)
    print("4-DOF SIMULATION (URDF) vs. HARDWARE MODEL & FIRMWARE DISCREPANCY SUMMARY")
    print("(Deterministic values from code constants; no fabricated physical measurements)")
    print("=" * 84)
    print(f"{'Pose':12s} | {'PWM Closed (mm)':>15s} | {'L3(s4) Shift (mm)':>17s} | {'Total PWM+L3 (mm)':>17s} | {'Nominal Link Diff':>17s}")
    print("-" * 84)
    for r in pose_rows:
        print(
            f"{r['name']:12s} | {r['pwm_closed_mm']:15.3f} | {r['l3_shift_mm']:17.3f} | "
            f"{r['total_hw_mm']:17.3f} | {r['nominal_diff_mm']:14.3f} mm"
        )
    print("-" * 84)
    print(f"20 Hz Sine Sweep (401 pts, Int-only): mean={si_traj['mean']:.3f} mm, rms={si_traj['rms']:.3f} mm, max={si_traj['max']:.3f} mm")
    print(f"20 Hz Sine Sweep (401 pts, PWM+Int):  mean={sp_traj['mean']:.3f} mm, rms={sp_traj['rms']:.3f} mm, max={sp_traj['max']:.3f} mm")
    print(f"500 Random Poses (PWM+Int):           mean={sp_rand['mean']:.3f} mm, median={sp_rand['median']:.3f} mm, p95={sp_rand['p95']:.3f} mm, max={sp_rand['max']:.3f} mm")
    print(f"500 Random Poses (Nom vs Calib):      mean={sn_rand['mean']:.3f} mm, min={sn_rand['min']:.3f} mm, max={sn_rand['max']:.3f} mm")

    out_path = os.path.join(REPO_ROOT, "docs", "sim_vs_firmware_discrepancy.png")
    if save_figure(pose_rows, times, err_int, err_pwm, rand_pwm, rand_nom, out_path):
        print(f"Saved discrepancy plot -> {out_path}")


if __name__ == "__main__":
    main()
