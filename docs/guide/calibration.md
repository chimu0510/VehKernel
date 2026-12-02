# Vehicle Calibration Guide

This guide covers bringing up and calibrating a Vehkernel vehicle from an uncalibrated MCU and stock vehicle profile to a flight/drive-ready navigation stack, using `vk_calibrate` (ADR-0030, Spec 0019).

## Overview and Responsibility Split

Vehkernel splits calibration between the MCU and the companion/host computer:

- **MCU (real-time parameters in Flash)**: stores `SENS_BOARD_ROT`, `SENS_TRIM_{ROLL,PITCH,YAW}`, `CAL_GYR_*`, `CAL_ACC_*`, `CAL_MAG_*`, `RCn_*`, `RC_MAP_*`, `FRAME_TYPE`, `WHL_*`, `MOTn_*`, and the six 31-bit calibration fingerprints (`CAL_GYR_FP`, `CAL_ACC_FP`, `CAL_TRIM_FP`, `CAL_MAG_FP`, `CAL_MOT_FP`, `CAL_RC_FP`).
- **Companion computer (perception extrinsics & reports)**:
  - Calibrated sensor poses (`pose = { xyz = [...], rpy_deg = [...] }`) are written to `~/.config/vehkernel/vehicles/<vehicle>.toml`. If the active profile is a shipped profile in `bridge/vehkernel_bringup/vehicles/`, `vk_calibrate` copies it to `~/.config/vehkernel/vehicles/` first (with a `.toml.bak` backup) so your repository checkout stays clean.
  - Companion-side L3 fingerprints and quality reports (inlier ratios, RMS errors, scan-match confidence) are saved under `~/.local/share/vehkernel/calibration/<vehicle>.toml`.

## Bring-Up Order (L0 to L3)

`vk_calibrate` enforces a dependency-locked directed acyclic graph (DAG). A step whose required upstream steps are not `VALID` is `LOCKED` and cannot be started. Changing an upstream parameter (for example `SENS_BOARD_ROT`) or re-calibrating an upstream step changes its fingerprint and marks downstream steps `STALE`.

| Level | Step ID | Mode | Upstream Dependencies | Output |
|---|---|---|---|---|
| **L0** | `board_orientation` | Config | None | `SENS_BOARD_ROT` |
| **L0** | `frame_geometry` | Config | None | `FRAME_TYPE`, `WHL_RADIUS`, `WHL_TRACK` |
| **L1** | `gyro_bias` | Auto (stationary) | `board_orientation` | `CAL_GYR_{X,Y,Z}OFF`, `CAL_GYR_FP` |
| **L1** | `accel_6face` | Assisted (6 faces or conditioned subset) | `board_orientation` | `CAL_ACC_{X,Y,Z}{OFF,SCALE}`, `CAL_ACC_FP` |
| **L1** | `mag_3d` | Assisted (3D rotation) | `board_orientation` | `CAL_MAG_{X,Y,Z}{OFF,SCALE}`, `CAL_MAG_FP` |
| **L1** | `radio_rc` | Assisted (stick sweep) | None | `RC{1..4}_{MIN,TRIM,MAX,REV}`, `RC_MAP_*`, `CAL_RC_FP` |
| **L2** | `board_alignment` | Assisted (level + nose-down >= 30 deg) | `accel_6face` | `SENS_TRIM_{ROLL,PITCH,YAW}`, `CAL_TRIM_FP` |
| **L2** | `motor_id` | Floor Auto-ID or Bench | `board_orientation`, `frame_geometry`, `gyro_bias`, `accel_6face`, `board_alignment` | `WHL_*_OUT`, `MOTn_REV`, `MOTn_ENC_CH`, `MOTn_ENC_REV`, `CAL_MOT_FP` |
| **L3** | `rgbd_tilt_height` | Auto (RANSAC floor plane) | `board_alignment` | Camera `roll`, `pitch`, `z` in user vehicle profile |
| **L3** | `lidar_orientation` | Semi-auto (spin + 0.5 m forward) | `gyro_bias`, `motor_id` | LiDAR `roll` (0 vs 180) and `yaw` in user vehicle profile |
| **L3** | `rgbd_yaw` | Auto / Assisted (wall alignment) | `rgbd_tilt_height`, `lidar_orientation` | Camera `yaw` in user vehicle profile |

## Motor Calibration: Floor Auto-ID vs Bench Mode

`motor_id` uses bounded open-loop actuator pulses (`actuator_pulse`, `TEST` mode only) so an inverted encoder never causes closed-loop PID runaway. Choose the mode that fits your environment:

- **Floor Auto-Identification**:
  - Use on a flat, clear floor with at least 1 m of free space.
  - Sends a gentle forward/return pulse to each output and uses calibrated IMU `a_x` and `omega_z` (and optional 2D LiDAR scan matching) to identify wheel side, motor polarity (`MOTn_REV`), dynamic hardware encoder channel binding (`MOTn_ENC_CH`), and encoder polarity (`MOTn_ENC_REV`).
  - If floor traction is uneven or the IMU signal-to-noise ratio falls below the confidence gate, `motor_id` refuses to commit and offers Bench Calibration.
- **Bench Calibration**:
  - Use with wheels lifted safely off the ground.
  - Pulses each output gently while the operator confirms which side spun and in which direction; encoder channel binding (`MOTn_ENC_CH`) and polarity (`MOTn_ENC_REV`) are detected automatically from encoder motion.

## Arming Checks (`COM_ARM_CHECK`)

The commander recomputes all six MCU fingerprints at boot and on every `parameter_update`. Enable enforcement per bit in `COM_ARM_CHECK`:

| Bit | Mask | Name | Enforced Fingerprints |
|---|---|---|---|
| 0 | `1` | `ACT_POWER` | Actuator power / battery readiness (default on) |
| 1 | `2` | `CAL_IMU` | `CAL_GYR_FP`, `CAL_ACC_FP`, `CAL_TRIM_FP` |
| 2 | `4` | `CAL_MAG` | `CAL_MAG_FP` |
| 3 | `8` | `CAL_MOT` | `CAL_MOT_FP` |
| 4 | `16` | `CAL_RC` | `CAL_RC_FP` |

`CAL_*` bits default to `0` so SITL and bench bring-up stay unblocked until enabled for deployment (for example `COM_ARM_CHECK = 31` to enforce all checks).

## CLI Usage Examples

Connect via `vehkernel_bridge` (companion/ROS2 mode, default when the Bridge owns the serial Link):

```bash
source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 run vehkernel_calibrate vk_calibrate --transport ros2 --vehicle wheeltec-4wd-diff
```

Connect directly over `vklink` (bench MCU-only calibration without ROS2):

```bash
vk_calibrate --transport direct --serial /dev/vk-mcu
```

Show current DAG status and run a specific step non-interactively:

```bash
ros2 run vehkernel_calibrate vk_calibrate --transport ros2 --vehicle wheeltec-4wd-diff --status
ros2 run vehkernel_calibrate vk_calibrate --transport ros2 --vehicle wheeltec-4wd-diff --step gyro_bias
```

## Practical Bring-Up Notes

- **Reboot MCU after L0 geometry or orientation changes**: `SENS_BOARD_ROT`, `FRAME_TYPE`, `WHL_RADIUS`, and `WHL_TRACK` are marked `reboot_required`. After committing `board_orientation` or `frame_geometry`, wait for Flash persistence (`unsaved == 0`) and reset or power-cycle the MCU before running downstream steps or SLAM.
  - Reference geometry for the shipped `wheeltec-4wd-diff` profile (`four_wheel_diff_bs`, `MD60N_18` 1:18 gearbox with 500-line GMR encoders): `FRAME_TYPE = 0` (`DIFF_2WD`), `WHL_RADIUS = 0.1065` m (0.213 m tire diameter), `WHL_TRACK = 0.573` m, `MOT1_CPR = MOT2_CPR = 36000` (`4 × 500 × 18`). Verify by driving 1.0 m in a straight line and confirming `/odom` displacement matches within a few centimetres.
- **L3 extrinsics require live sensor topics**: before running `rgbd_tilt_height`, `lidar_orientation`, or `rgbd_yaw`, start `sensors.launch.py` (or `navigation.launch.py`) so `/<camera>/points` and `/<lidar>/scan` are actively publishing; otherwise the step exits with `telemetry_timeout`.
- **Single user vehicle profile**: keep any machine-specific overrides (such as per-device `serial = "..."` or `port_path = "..."` for udev disambiguation) inside `~/.config/vehkernel/vehicles/<vehicle>.toml`, and always pass the bare profile name (`--vehicle wheeltec-4wd-diff` and `vehicle:=wheeltec-4wd-diff`) to both `vk_calibrate` and `navigation.launch.py`. Avoid maintaining a separate custom path (for example `~/.config/vehkernel/vehicle.toml`) unless it is a symlink to `~/.config/vehkernel/vehicles/<vehicle>.toml`, so L3 extrinsic updates are never written to a different file than the one navigation loads.
- **Restart navigation after L3 commits**: `robot_state_publisher` publishes `/tf_static` once at startup from the vehicle profile. After committing L3 steps, restart `navigation.launch.py` so the updated sensor `xyz` and `rpy_deg` take effect:

```bash
ros2 launch vehkernel_bringup navigation.launch.py vehicle:=wheeltec-4wd-diff
```

## Live Preview and Post-Calibration Verification (`vk_verify`)

To tune camera bracket pitch, inspect live floor inliers, check 2D LiDAR-to-RGB-D alignment, verify footprint boundaries, and export quantitative verification reports before or after L3 calibration, run `vk_verify` (Web UI or live terminal dashboard):

```bash
ros2 run vehkernel_calibrate vk_verify --web --vehicle wheeltec-4wd-diff --port 8765
ros2 run vehkernel_calibrate vk_verify --cli --vehicle wheeltec-4wd-diff
```

See the [Sensor Extrinsic and Odometry Verification Guide](sensor-verification.md) for the full six-stage field procedure, acceptance thresholds, and report format.
