# 4-DOF (`R-3R`) ESP32 Robotic Arm — Unified CAD, URDF & ROS 2 Humble Package

**Course:** SM3012 — Advanced Cyber Physical Production System  
**Institution:** Indian Institute of Information Technology, Design and Manufacturing (IIITDM), Jabalpur  
**Instructor:** Dr. Sunil Agrawal  
**Group 5 Authors:**  
- **Nallimilli Sarath Pavan Kumar Reddy** (`24BSM040`, `24bsm040@iiitdmj.ac.in`)  
- **Palthi Anji** (`24BSM041`, `24bsm041@iiitdmj.ac.in`)

---

## Overview

This repository provides a **1:1 unified digital twin and hardware package** for our physical **4-DOF (`R-3R`) ESP32 + PCA9685 robotic arm**, aligning:
1. **SolidWorks 2022 CAD Parts & Assembly** ([`cad/`](cad/)), neutral **STEP AP214** exports, and preview renders ([`preview.png`](preview.png)).
2. **Binary STL Link Meshes in Meters** ([`meshes/`](meshes/)) exported with non-translated link origins (`Z+` up, `+X` reach).
3. **Calibrated URDF Model** ([`urdf/esp_4dof_arm.urdf`](urdf/esp_4dof_arm.urdf)) using exact SolidWorks physical mass, center-of-mass, and inertia tensors.
4. **ROS 2 Humble `ament_python` Package (`esp_4dof_arm`)** with RViz2 visualization, continuous 20 Hz sinusoidal joint animation, TF2 forward kinematics verification, and offline verification tests.
5. **ESP32 Firmware & Python Control Suite** ([`hardware_esp32_arm/`](hardware_esp32_arm/)) synchronized identically with the URDF joint chain (`COLCON_IGNORE` excludes it from `colcon build`).

---

## Kinematic Chain & Calibration Parameters

Synchronized identically across SolidWorks CAD, [`urdf/esp_4dof_arm.urdf`](urdf/esp_4dof_arm.urdf), [`esp_4dof_arm/kinematics_core.py`](esp_4dof_arm/kinematics_core.py), and [`hardware_esp32_arm/kinematics.py`](hardware_esp32_arm/kinematics.py):

| Parameter / Joint | Parent → Child | Origin (`xyz` m) | Axis | Limits (rad) | Physical Mapping (`s0..s3` in deg) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `joint1_base_yaw` | `base_link` → `turntable_link` | `0.0 0.0 0.080` | `0 0 1` | `[0.349066, 3.141593]` (`20°..180°`) | $\theta_0 = s_0$ |
| `joint2_shoulder` | `turntable_link` → `link1` | `0.0 0.0 0.040` | `0 -1 0` | `[1.047198, 3.141593]` (`60°..180°`) | $\theta_1 = 60^\circ + s_1$ ($s_1 \in [0^\circ, 120^\circ]$) |
| `joint3_elbow` | `link1` → `link2` | `0.190 0.0 0.0` | `0 -1 0` | `[-0.785398, 1.919862]` (`-45°..110°`) | $\theta_2 = s_2 - 45^\circ$ ($s_2 \in [0^\circ, 155^\circ]$) |
| `joint4_wrist` | `link2` → `wrist_gripper_link` | `0.135 0.0 0.0` | `0 -1 0` | `[-1.570796, 1.221730]` (`-90°..70°`) | $\theta_3 = s_3 - 90^\circ$ ($s_3 \in [0^\circ, 160^\circ]$) |
| `joint5_tcp` (`fixed`) | `wrist_gripper_link` → `tool_tip` | `0.165 0.0 0.0` | — | Fixed closed-jaw TCP | $L_3 = 0.165\text{ m}$ ($s_4 = 65^\circ$) |

- **Effective Link Lengths:** $L_0 = 0.080 + 0.040 = 0.120\text{ m}$, $L_1 = 0.190\text{ m}$, $L_2 = 0.135\text{ m}$, $L_3 = 0.165\text{ m}$ (closed jaw; hardware `kinematics.py` dynamically scales $L_3(s_4)$ from `0.145 m` open to `0.165 m` closed).
- **Predefined Hardware Poses:**
  - **HOME:** `(90°, 0°, 155°, 140°, 65°)` → `TCP = (0.0000, -0.1643, +0.2019) m`
  - **STAND (closed-jaw URDF / open-jaw HW):** `(90°, 25°, 80°, 160°)` → `TCP = (0.0000, -0.2134, +0.3975) m` (URDF fixed `L3=0.165 m`) / `(-0.1937, +0.4010) m` (HW `s4=0°, L3=0.145 m`)
  - **SIT:** `(90°, 110°, 130°, 10°, 65°)` → `TCP = (0.0000, -0.3864, +0.0370) m`

---

## SolidWorks Physical & Mass Properties

Extracted directly from the SolidWorks 2022 models (MKS units, non-translated local link origin):

| Link | Mass (kg) | CoM `(x, y, z)` (m) | STL Triangles | Bounding Box `(X, Y, Z)` (m) |
| :--- | :--- | :--- | :--- | :--- |
| `base_link` | `1.012321` | `(0.000000, 0.000000, 0.038380)` | `252` | `[-0.070, 0.070] × [-0.070, 0.070] × [0.000, 0.080]` |
| `turntable_link` | `0.104666` | `(0.000000, -0.002884, 0.019071)` | `310` | `[-0.035, 0.035] × [-0.036, 0.035] × [0.000, 0.056]` |
| `link1` | `0.179533` | `(0.098462, 0.001219, 0.000000)` | `274` | `[-0.021, 0.209] × [-0.014, 0.024] × [-0.021, 0.021]` |
| `link2` | `0.104494` | `(0.070511, -0.001367, 0.000000)` | `282` | `[-0.018, 0.151] × [-0.022, 0.012] × [-0.018, 0.018]` |
| `wrist_gripper_link` | `0.122554` | `(0.061819, 0.000000, 0.000000)` | `212` | `[-0.015, 0.165] × [-0.028, 0.028] × [-0.015, 0.015]` |

---

## Directory Structure

```text
esp_4dof_arm/
├── cad/                                # SolidWorks .SLDPRT, .SLDASM, .STEP, and .png renders
├── config/
│   └── joint_names_esp_4dof_arm.yaml
├── esp_4dof_arm/                       # ROS 2 Python nodes & kinematics module
│   ├── __init__.py
│   ├── kinematics_core.py              # Synchronized 4-DOF FK & servo<->URDF mapping
│   ├── sine_wave_joint_publisher.py    # 20 Hz multi-joint sinusoidal trajectory publisher
│   ├── forward_kinematics_verifier.py  # Live TF2 vs analytic FK validator node
│   └── test_fk_standalone.py           # Offline URDF XML + 500-pose FK verification
├── hardware_esp32_arm/                 # ESP32 + PCA9685 firmware, FK/IK Tkinter UIs, MediaPipe tracker
│   └── COLCON_IGNORE                   # Prevents colcon from treating hardware scripts as a ROS package
├── launch/
│   ├── display.launch.py               # URDF + joint_state_publisher_gui + RViz2
│   ├── animate.launch.py               # URDF + 20 Hz sinusoidal joint animator + RViz2
│   └── verify_fk.launch.py             # Headless TF2 forward kinematics verification
├── meshes/                             # Binary .STL files in meters (non-translated link origins)
├── resource/esp_4dof_arm
├── rviz/esp_4dof_arm.rviz              # Preconfigured RViz2 RobotModel + TF view
├── urdf/esp_4dof_arm.urdf
├── package.xml
├── setup.py
├── setup.cfg
└── preview.png                         # SolidWorks 2022 full assembly isometric preview
```

---

## Build & Run (ROS 2 Humble on Ubuntu 22.04)

```bash
mkdir -p ~/ros2_ws/src
cp -r esp_4rdof ~/ros2_ws/src/esp_4dof_arm
cd ~/ros2_ws
colcon build --packages-select esp_4dof_arm
source install/setup.bash
```

### 1. Interactive RViz2 Inspection
```bash
ros2 launch esp_4dof_arm display.launch.py
```

### 2. Continuous 20 Hz Sinusoidal Motion in RViz2
```bash
ros2 launch esp_4dof_arm animate.launch.py
```

### 3. Live TF2 Forward Kinematics Verification
```bash
ros2 launch esp_4dof_arm verify_fk.launch.py
```

### 4. Offline Verification (No ROS Required)
```bash
python3 esp_4dof_arm/test_fk_standalone.py
python3 hardware_esp32_arm/kinematics.py
```
