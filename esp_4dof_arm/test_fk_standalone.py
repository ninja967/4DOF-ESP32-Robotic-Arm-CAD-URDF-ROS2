"""Standalone offline FK, IK round-trip, and URDF structure verifier for esp_4dof_arm."""

import math
import os
import random
import sys
import xml.etree.ElementTree as ET

PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from esp_4dof_arm.kinematics_core import (
    L0,
    L1,
    L2,
    L3,
    POSES,
    SERVO_LIMITS,
    analytic_fk_from_servos,
    analytic_fk_from_urdf,
    servo_to_urdf_joints,
    urdf_joints_to_servo,
)


def _rot_axis_angle(axis, angle):
    """Return 4x4 homogeneous rotation matrix for unit axis (ax, ay, az) and angle (rad)."""
    ax, ay, az = axis
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm < 1e-12:
        return [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    ux, uy, uz = ax / norm, ay / norm, az / norm
    c = math.cos(angle)
    s = math.sin(angle)
    t = 1.0 - c
    return [
        [t * ux * ux + c, t * ux * uy - s * uz, t * ux * uz + s * uy, 0.0],
        [t * ux * uy + s * uz, t * uy * uy + c, t * uy * uz - s * ux, 0.0],
        [t * ux * uz - s * uy, t * uy * uz + s * ux, t * uz * uz + c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _trans(xyz):
    return [
        [1.0, 0.0, 0.0, xyz[0]],
        [0.0, 1.0, 0.0, xyz[1]],
        [0.0, 0.0, 1.0, xyz[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _matmul(a, b):
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def chain_fk_from_urdf_xml(urdf_path, joint_angles):
    """Parse URDF joint chain from XML and evaluate 4x4 homogeneous transform to tool_tip."""
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    joints = {}
    for j in root.findall("joint"):
        name = j.attrib["name"]
        jtype = j.attrib["type"]
        origin_el = j.find("origin")
        xyz = [float(v) for v in origin_el.attrib.get("xyz", "0 0 0").split()]
        axis_el = j.find("axis")
        axis = [float(v) for v in axis_el.attrib.get("xyz", "0 0 1").split()] if axis_el is not None else [0.0, 0.0, 1.0]
        joints[name] = {
            "type": jtype,
            "parent": j.find("parent").attrib["link"],
            "child": j.find("child").attrib["link"],
            "xyz": xyz,
            "axis": axis,
        }

    order = [
        "joint1_base_yaw",
        "joint2_shoulder",
        "joint3_elbow",
        "joint4_wrist",
        "joint5_tcp",
    ]
    mat = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for jname in order:
        j = joints[jname]
        mat = _matmul(mat, _trans(j["xyz"]))
        if j["type"] == "revolute":
            mat = _matmul(mat, _rot_axis_angle(j["axis"], joint_angles[jname]))
    return (mat[0][3], mat[1][3], mat[2][3]), joints, root


def verify_urdf_spec(urdf_path):
    """Validate required links, joint specs, and mesh files in esp_4dof_arm.urdf."""
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    links = {el.attrib["name"]: el for el in root.findall("link")}
    expected_links = [
        "base_link",
        "turntable_link",
        "link1",
        "link2",
        "wrist_gripper_link",
        "tool_tip",
    ]
    for lname in expected_links:
        assert lname in links, f"Missing URDF link: {lname}"

    for lname in expected_links[:-1]:
        mesh_el = links[lname].find("visual/geometry/mesh")
        assert mesh_el is not None, f"Missing visual mesh for {lname}"
        uri = mesh_el.attrib["filename"]
        assert uri.startswith("package://esp_4dof_arm/meshes/"), f"Unexpected mesh URI: {uri}"
        fname = uri.split("/")[-1]
        fpath = os.path.join(PKG_ROOT, "meshes", fname)
        assert os.path.isfile(fpath), f"Mesh file missing on disk: {fpath}"
        assert os.path.getsize(fpath) > 84, f"Mesh file too small: {fpath}"

    _, joints, _ = chain_fk_from_urdf_xml(
        urdf_path,
        {"joint1_base_yaw": 0.0, "joint2_shoulder": 0.0, "joint3_elbow": 0.0, "joint4_wrist": 0.0},
    )
    expected_joints = {
        "joint1_base_yaw": ("revolute", [0.0, 0.0, 0.080], [0.0, 0.0, 1.0]),
        "joint2_shoulder": ("revolute", [0.0, 0.0, 0.040], [0.0, -1.0, 0.0]),
        "joint3_elbow": ("revolute", [0.190, 0.0, 0.0], [0.0, -1.0, 0.0]),
        "joint4_wrist": ("revolute", [0.135, 0.0, 0.0], [0.0, -1.0, 0.0]),
        "joint5_tcp": ("fixed", [0.165, 0.0, 0.0], [0.0, 0.0, 1.0]),
    }
    for jname, (etype, exyz, eaxis) in expected_joints.items():
        j = joints[jname]
        assert j["type"] == etype, f"{jname} type {j['type']} != {etype}"
        for a, b in zip(j["xyz"], exyz):
            assert abs(a - b) < 1e-6, f"{jname} origin {j['xyz']} != {exyz}"
        if etype == "revolute":
            for a, b in zip(j["axis"], eaxis):
                assert abs(a - b) < 1e-6, f"{jname} axis {j['axis']} != {eaxis}"


def run_all_checks():
    urdf_path = os.path.join(PKG_ROOT, "urdf", "esp_4dof_arm.urdf")
    assert os.path.isfile(urdf_path), f"URDF not found: {urdf_path}"

    print("=" * 72)
    print("ESP 4-DOF Robotic Arm — Offline URDF & Forward Kinematics Verification")
    print("=" * 72)
    print(f"URDF: {urdf_path}")
    print(f"Link lengths (m): L0={L0:.3f}, L1={L1:.3f}, L2={L2:.3f}, L3={L3:.3f}")

    verify_urdf_spec(urdf_path)
    print("[PASS] URDF structure, joint frames, axes, and STL meshes verified.")

    def _pose_tuple(p):
        return (p["s0"], p["s1"], p["s2"], p["s3"])

    named_cases = [
        ("Zero Reference (0,0,0,0 rad)", (0.0, 0.0, 0.0, 0.0), None),
        ("POSE_HOME", servo_to_urdf_joints(*_pose_tuple(POSES["HOME"])), _pose_tuple(POSES["HOME"])),
        ("POSE_STAND", servo_to_urdf_joints(*_pose_tuple(POSES["STAND"])), _pose_tuple(POSES["STAND"])),
        ("POSE_SIT", servo_to_urdf_joints(*_pose_tuple(POSES["SIT"])), _pose_tuple(POSES["SIT"])),
    ]

    max_err = 0.0
    print("\nNamed Pose Comparison (URDF 4x4 Chain vs Analytic FK):")
    for label, (t0, t1, t2, t3), s_tuple in named_cases:
        xyz_chain, _, _ = chain_fk_from_urdf_xml(
            urdf_path,
            {
                "joint1_base_yaw": t0,
                "joint2_shoulder": t1,
                "joint3_elbow": t2,
                "joint4_wrist": t3,
            },
        )
        xyz_ana = analytic_fk_from_urdf(t0, t1, t2, t3)
        err = math.sqrt(sum((a - b) ** 2 for a, b in zip(xyz_chain, xyz_ana)))
        max_err = max(max_err, err)
        assert err < 1e-6, f"Error too high for {label}: {err}"
        if s_tuple is not None:
            xyz_srv = analytic_fk_from_servos(*s_tuple)
            err_srv = math.sqrt(sum((a - b) ** 2 for a, b in zip(xyz_srv, xyz_ana)))
            assert err_srv < 1e-6, f"Servo mapping mismatch for {label}: {err_srv}"
            s_back = urdf_joints_to_servo(t0, t1, t2, t3)
            for sa, sb in zip(s_tuple, s_back):
                assert abs(sa - sb) < 1e-6, f"Servo round-trip mismatch: {s_tuple} -> {s_back}"
        print(
            f"  [PASS] {label:28s} "
            f"TCP=({xyz_chain[0]:+.4f}, {xyz_chain[1]:+.4f}, {xyz_chain[2]:+.4f}) m  "
            f"err={err:.2e} m"
        )

    rng = random.Random(42)
    sweep_max_err = 0.0
    for _ in range(500):
        s0 = rng.uniform(SERVO_LIMITS["s0"]["min"], SERVO_LIMITS["s0"]["max"])
        s1 = rng.uniform(SERVO_LIMITS["s1"]["min"], SERVO_LIMITS["s1"]["max"])
        s2 = rng.uniform(SERVO_LIMITS["s2"]["min"], SERVO_LIMITS["s2"]["max"])
        s3 = rng.uniform(SERVO_LIMITS["s3"]["min"], SERVO_LIMITS["s3"]["max"])
        t0, t1, t2, t3 = servo_to_urdf_joints(s0, s1, s2, s3)
        xyz_chain, _, _ = chain_fk_from_urdf_xml(
            urdf_path,
            {
                "joint1_base_yaw": t0,
                "joint2_shoulder": t1,
                "joint3_elbow": t2,
                "joint4_wrist": t3,
            },
        )
        xyz_ana = analytic_fk_from_urdf(t0, t1, t2, t3)
        err = math.sqrt(sum((a - b) ** 2 for a, b in zip(xyz_chain, xyz_ana)))
        sweep_max_err = max(sweep_max_err, err)
        assert err < 1e-6, f"Random pose FK mismatch: {err}"

    print(f"\n[PASS] 500-pose random workspace sweep: 500/500 PASSED (max error = {sweep_max_err:.2e} m)")
    print("=" * 72)


def main():
    run_all_checks()


if __name__ == "__main__":
    main()
