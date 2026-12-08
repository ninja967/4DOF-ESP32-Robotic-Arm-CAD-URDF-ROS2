#!/usr/bin/env python3
"""
Calibrated Kinematics Core for the 4-DOF (R-3R) ESP32 Robotic Arm.
Synchronized identically with hardware_esp32_arm/kinematics.py and urdf/esp_4dof_arm.urdf.
"""

import math

L0 = 0.120   # 0.080 (base) + 0.040 (turntable shoulder pivot)
L1 = 0.190   # Upper arm length (m)
L2 = 0.135   # Forearm length (m)
L3 = 0.165   # Closed-jaw wrist-to-TCP length (m)

ELBOW_HOME = 155
WRIST_HOME = 140
GRIPPER_HOME = 65

SERVO_LIMITS = {
    "s0": {"min": 20.0, "max": 180.0, "name": "base"},
    "s1": {"min": 0.0,  "max": 120.0, "name": "shoulder"},
    "s2": {"min": 0.0,  "max": 155.0, "name": "elbow"},
    "s3": {"min": 0.0,  "max": 160.0, "name": "wrist"},
}

POSES = {
    "HOME":  {"s0": 90.0, "s1": 0.0,   "s2": 155.0, "s3": 140.0},
    "STAND": {"s0": 90.0, "s1": 25.0,  "s2": 80.0,  "s3": 160.0},
    "SIT":   {"s0": 90.0, "s1": 110.0, "s2": 130.0, "s3": 10.0},
}


def servo_to_urdf_joints(s0, s1, s2, s3):
    """Maps physical servo angles (deg) to URDF joint angles (rad): (t0, t1, t2, t3)."""
    t0 = math.radians(s0)
    t1 = math.radians(60.0 + s1)
    t2 = math.radians(s2 - 45.0)
    t3 = math.radians(s3 - 90.0)
    return t0, t1, t2, t3


def urdf_joints_to_servo(t0, t1, t2, t3):
    """Maps URDF joint angles (rad) back to physical servo angles (deg)."""
    def wrap_180(deg):
        return (deg + 180.0) % 360.0 - 180.0

    s0 = math.degrees(t0)
    s1 = (math.degrees(t1) % 360.0) - 60.0
    s2 = 45.0 + wrap_180(math.degrees(t2))
    s3 = 90.0 + wrap_180(math.degrees(t3))
    return s0, s1, s2, s3


def analytic_fk_from_urdf(t0, t1, t2, t3):
    """Exact 3D forward kinematics (x, y, z) in meters from URDF joint angles (rad)."""
    wrist_angle = t1 + t2 + t3
    r = L1 * math.cos(t1) + L2 * math.cos(t1 + t2) + L3 * math.cos(wrist_angle)
    z = L0 + L1 * math.sin(t1) + L2 * math.sin(t1 + t2) + L3 * math.sin(wrist_angle)
    x = r * math.cos(t0)
    y = r * math.sin(t0)
    return x, y, z


def analytic_fk_from_servos(s0, s1, s2, s3):
    """Exact 3D forward kinematics (x, y, z) in meters from physical servo angles (deg)."""
    t0, t1, t2, t3 = servo_to_urdf_joints(s0, s1, s2, s3)
    return analytic_fk_from_urdf(t0, t1, t2, t3)
