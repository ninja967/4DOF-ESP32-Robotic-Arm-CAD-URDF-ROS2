# 4-DOF (`R-3R`) ESP32 Robotic Arm — Unified CAD, URDF & ROS 2 Humble Package

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue.svg)](https://docs.ros.org/en/humble/)
[![Hardware: ESP32 + PCA9685](https://img.shields.io/badge/Hardware-ESP32_%2B_PCA9685-purple.svg)]()
[![Course: SM3012](https://img.shields.io/badge/Course-SM3012_CPPS-indigo.svg)]()
[![Institution: IIITDM Jabalpur](https://img.shields.io/badge/IIITDM-Jabalpur-orange.svg)]()
[![CAD: SolidWorks 2022](https://img.shields.io/badge/CAD-SolidWorks_2022-red.svg)](https://www.solidworks.com/)
[![Kinematics: Verified](https://img.shields.io/badge/FK_%26_IK_Verification-500%2F500_Passed-brightgreen.svg)]()
[![License: BSD-3-Clause](https://img.shields.io/badge/License-BSD_3--Clause-green.svg)](https://opensource.org/licenses/BSD-3-Clause)

> **Course Project — SM3012: Advanced Cyber Physical Production System**  
> **Indian Institute of Information Technology, Design and Manufacturing, Jabalpur (IIITDM Jabalpur)**  
> **Instructor:** Dr. Sunil Agrawal  
> **Project Report (Google Docs):** [View Full Project Report](https://docs.google.com/document/d/1yiFn8U5O0gYC5eSpzd3RAY4M1dO5dmvEBKyLmAvZogE/edit)  
> **GitHub Repository:** [ninja967/4DOF-ESP32-Robotic-Arm-CAD-URDF-ROS2](https://github.com/ninja967/4DOF-ESP32-Robotic-Arm-CAD-URDF-ROS2)

---

## 👥 Group 5 Details

| Student Name | Roll Number | Institute Email ID | Contributions |
| :--- | :---: | :--- | :--- |
| **Nallimilli Sarath Pavan Kumar Reddy** | `24BSM040` | `24bsm040@iiitdmj.ac.in` | Group Leader • SolidWorks 2022 CAD, URDF Calibration, ROS 2 TF2 Package & ESP32 Hardware Integration |
| **Palthi Anji** | `24BSM041` | `24bsm041@iiitdmj.ac.in` | Member • Kinematic Modeling, Launch Orchestration, Hardware Testing & Documentation |

---

## 📌 Overview

This repository provides a **1:1 unified digital twin and physical hardware suite** for our **4-DOF (`R-3R`) + 1-Gripper ESP32 + PCA9685 robotic arm**, synchronizing:
1. **SolidWorks 2022 CAD Parts & Assembly** ([`cad/`](cad/)), neutral **STEP AP214** exports, and preview renders ([`preview.png`](preview.png)).
2. **Binary STL Link Meshes in Meters** ([`meshes/`](meshes/)) exported with non-translated link origins (`+Z` up, `+X` reach).
3. **Calibrated URDF Model** ([`urdf/esp_4dof_arm.urdf`](urdf/esp_4dof_arm.urdf)) using exact SolidWorks physical mass, center-of-mass, and inertia tensors.
4. **ROS 2 Humble `ament_python` Package (`esp_4dof_arm`)** featuring RViz2 interactive visualization, continuous 20 Hz sinusoidal joint animation, timestamp-matched TF2 forward kinematics verification, and offline 500-pose verification.
5. **ESP32 Firmware, Analytical IK & Vision Suite** ([`hardware_esp32_arm/`](hardware_esp32_arm/)) synchronized 1:1 with the URDF joint chain (`COLCON_IGNORE` excludes it from `colcon build`).

![4-DOF ESP32 Robotic Arm Preview](preview.png)

---

## 🔄 System Architecture

```mermaid
flowchart LR
    CAD["SolidWorks 2022 CAD<br/>5 Parts + 8 Mates"] -->|SI STLs + Inertias| URDF["esp_4dof_arm.urdf<br/>+ kinematics_core.py"]
    subgraph ROS2["ROS 2 Humble Digital Twin (Ubuntu 22.04)"]
      URDF -->|robot_description| RSP["robot_state_publisher"]
      GUI["joint_state_publisher_gui"] -->|/joint_states| RSP
      SINE["sine_wave_joint_publisher (20 Hz)"] -->|/joint_states| RSP
      VERIF["forward_kinematics_verifier"] -->|/joint_states| RSP
      RSP -->|/tf & /tf_static| RVIZ["RViz2 Animation"]
      RSP -->|/tf & /tf_static| VERIF
    end
    subgraph HW["Physical Hardware Subsystem (ESP32 + PCA9685)"]
      UI["test_FK_ui.py / test_IK_ui.py<br/>/ arm_controller.py"] -->|kinematics.py| COLL["3D FK/IK + 3.5 cm<br/>Self-Collision Check"]
      COLL -->|Serial 115200 baud| ESP["esp_code.ino (ESP32)"]
      ESP -->|I2C 0x40 PWM 50 Hz| PCA["PCA9685 -> 5 Servos"]
    end
```

---

## 📐 Kinematic Chain & Calibration Parameters

Synchronized identically across SolidWorks CAD, [`urdf/esp_4dof_arm.urdf`](urdf/esp_4dof_arm.urdf), [`esp_4dof_arm/kinematics_core.py`](esp_4dof_arm/kinematics_core.py), and [`hardware_esp32_arm/kinematics.py`](hardware_esp32_arm/kinematics.py):

| Parameter / Joint | Parent → Child | Origin (`xyz` m) | Axis | Limits (rad) | Physical Mapping (`s0..s3` in deg) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `joint1_base_yaw` | `base_link` → `turntable_link` | `0.0 0.0 0.080` | `0 0 1` | `[0.349066, 3.141593]` (`20°..180°`) | $\theta_0 = s_0$ |
| `joint2_shoulder` | `turntable_link` → `link1` | `0.0 0.0 0.040` | `0 -1 0` | `[1.047198, 3.141593]` (`60°..180°`) | $\theta_1 = 60^\circ + s_1$ ($s_1 \in [0^\circ, 120^\circ]$) |
| `joint3_elbow` | `link1` → `link2` | `0.190 0.0 0.0` | `0 -1 0` | `[-0.785398, 1.919862]` (`-45°..110°`) | $\theta_2 = s_2 - 45^\circ$ ($s_2 \in [0^\circ, 155^\circ]$) |
| `joint4_wrist` | `link2` → `wrist_gripper_link` | `0.135 0.0 0.0` | `0 -1 0` | `[-1.570796, 1.221730]` (`-90°..70°`) | $\theta_3 = s_3 - 90^\circ$ ($s_3 \in [0^\circ, 160^\circ]$) |
| `joint5_tcp` (`fixed`) | `wrist_gripper_link` → `tool_tip` | `0.165 0.0 0.0` | — | Fixed closed-jaw TCP | $L_3 = 0.165\text{ m}$ ($s_4 = 65^\circ$) |

- **Effective Link Lengths:** $L_0 = 0.080 + 0.040 = 0.120\text{ m}$, $L_1 = 0.190\text{ m}$, $L_2 = 0.135\text{ m}$, $L_3 = 0.165\text{ m}$ (closed jaw; hardware `kinematics.py` scales $L_3(s_4)$ dynamically from `0.145 m` open to `0.165 m` closed).
- **Expected vs. Observed Verification Results (`esp_4dof_arm/test_fk_standalone.py` & `hardware_esp32_arm/kinematics.py`):**

| Test Case / Pose | Servo Angles `(s0, s1, s2, s3)` | Expected / Analytic FK `(X, Y, Z)` (m) | Observed URDF 4x4 Chain `(X, Y, Z)` (m) | Error (m) | Status |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Zero Reference** | `t = (0, 0, 0, 0) rad` | `(+0.4900, +0.0000, +0.1200)` | `(+0.4900, +0.0000, +0.1200)` | `0.00e+00` | **PASS** |
| **POSE_HOME** | `(90°, 0°, 155°, 140°)` | `(-0.0000, -0.1643, +0.2019)` | `(-0.0000, -0.1643, +0.2019)` | `5.55e-17` | **PASS** |
| **POSE_STAND** | `(90°, 25°, 80°, 160°)` | `(-0.0000, -0.2134, +0.3975)` | `(-0.0000, -0.2134, +0.3975)` | `6.21e-17` | **PASS** |
| **POSE_SIT** | `(90°, 110°, 130°, 10°)` | `(-0.0000, -0.3864, +0.0370)` | `(-0.0000, -0.3864, +0.0370)` | `3.47e-17` | **PASS** |
| **500-Pose Sweep** | Full `SERVO_LIMITS` grid | Closed-form 3D FK / IK | `500 / 500` passed (HW IK: `0.000000 m`) | `1.78e-16` max | **PASS** |

*(In hardware `kinematics.py`, `POSE_STAND` with open jaw `s4 = 0°` uses `L3 = 0.145 m` giving `Tip = (-0.0, -19.4, 40.1) cm`.)*

### Simulation (ROS 2 URDF) vs. Firmware & Model Discrepancy Analysis
All deviations below are computed deterministically from actual repository constants ([`urdf/esp_4dof_arm.urdf`](urdf/esp_4dof_arm.urdf), [`hardware_esp32_arm/kinematics.py`](hardware_esp32_arm/kinematics.py), [`hardware_esp32_arm/esp_code/esp_code.ino`](hardware_esp32_arm/esp_code/esp_code.ino), and [`hardware_esp32_arm/README.md`](hardware_esp32_arm/README.md)) via [`esp_4dof_arm/model_firmware_comparison.py`](esp_4dof_arm/model_firmware_comparison.py) (**no fabricated physical measurements**):

* **PWM & Integer Quantization (`esp_code.ino`)**: Firmware dispatches integer degrees and applies Arduino `map(angle, 0, 180, 150, 600)` integer division (`0.4°` PCA9685 tick steps, dropping odd integer degrees by `-0.2°`), yielding `0.950 mm` (`POSE_HOME`), `1.222 mm` (`POSE_STAND`), and `0.000 mm` (`POSE_SIT`, even angles), plus **Mean `3.148 mm` / RMS `3.592 mm` / Max `9.444 mm`** along the `20 Hz` sinusoidal sweep and **Mean `3.039 mm` / Max `9.049 mm`** across `500` random continuous poses.
* **Dynamic Gripper $L_3(s_4)$ Offset**: Static URDF `joint5_tcp` fixes `L3 = 0.165 m` (closed jaw), whereas `kinematics.py` contracts $L_3$ to `0.145 m` when open (`POSE_STAND`, `s4 = 0°`), creating an exact **`20.000 mm`** shift along the wrist axis (`21.090 mm` combined with PWM rounding).
* **Nominal Documentation vs. Calibrated URDF**: Updating uncalibrated nominal dimensions (`12.5/18.5/14.5/14.0–17.0 cm`) to calibrated links (`12.0/19.0/13.5/14.5–16.5 cm`) corrects a **`12.975–28.310 mm`** benchmark shift (**Mean `19.885 mm`** across 500 workspace poses).

![4-DOF URDF vs Hardware Model and Firmware Discrepancy](docs/sim_vs_firmware_discrepancy.png)

---

## 🛠️ SolidWorks Physical & Mass Properties

Extracted directly from the SolidWorks 2022 models (MKS units, single solid body per part, non-translated local link origin):

| Link | Mass (kg) | CoM `(x, y, z)` (m) | STL Triangles | Bounding Box `(X, Y, Z)` (m) |
| :--- | :--- | :--- | :--- | :--- |
| `base_link` | `1.012321` | `(0.000000, 0.000000, 0.038380)` | `252` | `[-0.070, 0.070] × [-0.070, 0.070] × [0.000, 0.080]` |
| `turntable_link` | `0.104666` | `(0.000000, -0.002884, 0.019071)` | `310` | `[-0.035, 0.035] × [-0.036, 0.035] × [0.000, 0.056]` |
| `link1` | `0.179533` | `(0.098462, 0.001219, 0.000000)` | `274` | `[-0.021, 0.209] × [-0.014, 0.024] × [-0.021, 0.021]` |
| `link2` | `0.104494` | `(0.070511, -0.001367, 0.000000)` | `282` | `[-0.018, 0.151] × [-0.022, 0.012] × [-0.018, 0.018]` |
| `wrist_gripper_link` | `0.122554` | `(0.061819, 0.000000, 0.000000)` | `212` | `[-0.015, 0.165] × [-0.028, 0.028] × [-0.015, 0.015]` |

---

## 📦 Directory Structure

```text
esp_4dof_arm/
├── cad/                                # SolidWorks .SLDPRT, .SLDASM, .STEP, and .png renders
├── config/
│   └── joint_names_esp_4dof_arm.yaml
├── docs/
│   └── sim_vs_firmware_discrepancy.png # Deterministic URDF vs firmware/gripper deviation plots
├── esp_4dof_arm/                       # ROS 2 Python nodes & kinematics module
│   ├── __init__.py
│   ├── kinematics_core.py              # Synchronized 4-DOF FK & servo<->URDF mapping
│   ├── sine_wave_joint_publisher.py    # 20 Hz multi-joint sinusoidal trajectory publisher
│   ├── forward_kinematics_verifier.py  # Timestamp-matched TF2 vs analytic FK validator node
│   ├── model_firmware_comparison.py    # Deterministic URDF vs PWM & calibration plot generator
│   └── test_fk_standalone.py           # Offline URDF XML + 500-pose FK verification
├── hardware_esp32_arm/                 # ESP32 + PCA9685 firmware, FK/IK Tkinter UIs, MediaPipe tracker
│   ├── COLCON_IGNORE                   # Prevents colcon from scanning hardware scripts
│   ├── Arm.txt, README.md              # Servo limits & hardware reference manual
│   ├── kinematics.py                   # 3D FK, analytical IK & 3.5 cm self-collision checker
│   ├── test_FK_ui.py, test_IK_ui.py    # Live Tkinter FK/IK GUIs & PySerial dispatch
│   ├── esp_code/esp_code.ino           # ESP32 + PCA9685 5-servo PWM controller firmware
│   └── arm_hand_tracker/               # MediaPipe hand-tracking + ESP32-CAM GUI
├── launch/
│   ├── display.launch.py               # URDF + joint_state_publisher_gui + RViz2
│   ├── animate.launch.py               # URDF + 20 Hz sinusoidal joint animator + RViz2
│   └── verify_fk.launch.py             # Headless TF2 forward kinematics verification
├── meshes/                             # Binary .STL files in meters (non-translated link origins)
├── resource/esp_4dof_arm
├── rviz/esp_4dof_arm.rviz              # Preconfigured RViz2 RobotModel + TF view
├── urdf/esp_4dof_arm.urdf              # Calibrated 4-DOF URDF with SolidWorks inertia tensors
├── package.xml                         # ROS 2 Humble package manifest (Format 3)
├── setup.py                            # ament_python build & console_scripts entry points
├── setup.cfg                           # Console script install path mapping
└── preview.png                         # SolidWorks 2022 full assembly isometric preview
```

---

## 💻 Dependencies, Build & Execution

### 1. Offline Verification (No ROS Required — Any OS)
```bash
python3 esp_4dof_arm/test_fk_standalone.py
python3 hardware_esp32_arm/kinematics.py
python3 esp_4dof_arm/model_firmware_comparison.py
```

### 2. ROS 2 Humble Build & Simulation (Ubuntu 22.04)
```bash
sudo apt update && sudo apt install -y \
  ros-humble-robot-state-publisher ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui ros-humble-tf2-ros \
  ros-humble-rviz2 python3-colcon-common-extensions

mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/ninja967/4DOF-ESP32-Robotic-Arm-CAD-URDF-ROS2.git esp_4dof_arm

cd ~/ros2_ws
colcon build --symlink-install --packages-select esp_4dof_arm
source /opt/ros/humble/setup.bash && source install/setup.bash

# Mode 1: Interactive RViz2 + 4-joint sliders
ros2 launch esp_4dof_arm display.launch.py

# Mode 2: Continuous 20 Hz multi-joint sinusoidal sweep in RViz2
ros2 launch esp_4dof_arm animate.launch.py

# Mode 3: Headless TF2 vs analytic FK verification (+ incomplete JointState boundary check)
ros2 launch esp_4dof_arm verify_fk.launch.py
```

### 3. Hardware Control & Vision GUIs (ESP32 Host)
Flash [`hardware_esp32_arm/esp_code/esp_code.ino`](hardware_esp32_arm/esp_code/esp_code.ino) using Arduino IDE (`Adafruit PWM Servo Driver Library`, `Wire.begin(21, 18)` in active code), connect over USB serial (`115200` baud), and launch:
```bash
pip install -r hardware_esp32_arm/arm_hand_tracker/requirements.txt
python3 hardware_esp32_arm/test_FK_ui.py
python3 hardware_esp32_arm/test_IK_ui.py
python3 hardware_esp32_arm/arm_hand_tracker/arm_controller.py
```

---

## 🛡️ Boundary & Safety Handling

- **Timestamp-Matched TF2 Verification**: `forward_kinematics_verifier.py` uses a two-phase state machine (`awaiting_tf` + `expected_stamp`) so `lookup_transform` verifies the exact transform produced for each published `JointState`, plus `test_missing_joint_state_boundary()` checks incomplete `['joint1_base_yaw', 'joint2_shoulder']` handling and `if rclpy.ok(): rclpy.shutdown()` avoids Ctrl+C double-shutdown tracebacks.
- **Hardware Self-Collision & PWM Keepalive**: `kinematics.py` rejects any pose or IK solution with non-adjacent link distance $d < 3.5\text{ cm}$, while `esp_code.ino` enforces hardware servo limits via `constrain()` and refreshes PCA9685 PWM pulses every `100 ms` (`holdServos()`).

---

## 📚 References & License

- [ROS 2 Humble Documentation (`robot_state_publisher`, `tf2_ros`, `rviz2`)](https://docs.ros.org/en/humble/)
- Adafruit PWM Servo Driver Library (PCA9685), Arduino-ESP32 Core, and Google MediaPipe
- John J. Craig, *Introduction to Robotics: Mechanics and Control* (4th Ed., Pearson, 2017)
- Course Material: **SM3012 — Advanced Cyber Physical Production System**, Dr. Sunil Agrawal, IIITDM Jabalpur
- **Backup Option 2 (2R Planar Arm) Repository:** [ninja967/2R-planar-link-with-forward-kinematics-using-TF2-and-rviz-animation](https://github.com/ninja967/2R-planar-link-with-forward-kinematics-using-TF2-and-rviz-animation)
- **License:** BSD-3-Clause
