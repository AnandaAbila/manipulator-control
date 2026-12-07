# Manipulator Control (4-DOF Vision-Guided Robotic Arm)

Low-cost 4-DOF robotic manipulator integrated with eye-to-hand computer vision for automated pick-and-place operations. Built with a split-compute architecture pairing **ROS 2 Humble** for visual localization and kinematics with an **STM32F103C8T6 (Blue Pill)** for deterministic real-time actuator control.

## System Architecture

```text
[Smartphone Camera] ──(USB / Wi-Fi Stream)──► [Vision Node (OpenCV)]
                                                       │ (x, y, z) target pose
                                                       ▼
[RViz2 / tf2 / URDF] ◄──────────────────── [Kinematics & Planner Node]
                                                       │ (θ1, θ2, θ3, θ4, gripper)
                                                       ▼
                                             [Serial Bridge Node]
                                                       │ USB / UART
                                                       ▼
[Limit Switches] ──► [STM32F103C8T6 Blue Pill] ──┬──► 4x A4988 Drivers ──► 4x NEMA 17 Steppers (J1–J4)
                     (Trapezoidal STEP/DIR + PWM) └──► 50 Hz PWM ─────────► MG996R Servo Gripper
```

### Hardware & Control Partitioning

1. **High-Level Processing (Ubuntu 22.04 + ROS 2 Humble):**
   * **Vision Node:** Processes calibrated monocular video frames (locked exposure/focus) using OpenCV (Gaussian filtering, HSV color segmentation / ArUco markers) and maps pixel centroids to robot base coordinates via eye-to-hand calibration (`cv2.calibrateHandEye` / 3x3 planar homography).
   * **Kinematics & Planner Node:** Computes Forward Kinematics using Denavit-Hartenberg (D-H) parameters and analytical geometric Inverse Kinematics (Law of Cosines) for the 4-DOF planar-revolute structure, paired with URDF modeling and `tf2` frame tracking.
   * **Serial Bridge Node:** Streams target joint angles and gripper states over USB/UART and monitors controller status.
2. **Low-Level Real-Time Control (STM32 Blue Pill):**
   * Generates hardware-timer `STEP/DIR` pulses with trapezoidal acceleration profiles for 4x NEMA 17 bipolar steppers (J1 Base, J2 Shoulder, J3 Elbow, J4 Wrist) driven by Allegro A4988 drivers at 1/16 microstepping.
   * Executes limit-switch homing routines to establish absolute zero references for open-loop stepper positioning.
   * Drives a TowerPro MG996R metal-gear servo gripper via 50 Hz PWM on an isolated 5–6 V buck converter rail (separate from the 12 V stepper VMOT supply).

## Validation Metrics

* **Positioning Accuracy:** Euclidean error $E = \sqrt{(\Delta X)^2 + (\Delta Y)^2 + (\Delta Z)^2}$ measured against calibrated workspace grid references.
* **Pick-and-Place Reliability:** Target $> 85\%$ success rate across 20 repeated trials with lightweight payloads ($\le 100\text{ g}$).
* **Cycle Time Profiling:** Breakdown across $t_{\text{vision}}$, $t_{\text{approach}}$, $t_{\text{grip}}$, and $t_{\text{place}}$.

## Planned Workspace Structure

```text
manipulator-control/
└── src/
    ├── arm_4dof_description/     # URDF/Xacro models, meshes, and RViz2 configs
    ├── manipulator_vision/       # Camera calibration, HSV/ArUco detection, hand-eye transform
    ├── manipulator_kinematics/   # Analytical FK/IK solver and joint trajectory generator
    ├── manipulator_bridge/       # ROS 2 <-> STM32 USB serial communication node
    └── manipulator_bringup/      # System launch files and hardware parameters
```

## Academic Context

Developed for the **Industrial Robotics (*Robotika Industri*)** course — Automation Engineering Technology (*Teknologi Rekayasa Otomasi*), Universitas Negeri Jakarta.
