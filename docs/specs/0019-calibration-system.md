# Spec 0019: Guided calibration with dependency locking

**Status**: in progress. Issue: [#232](https://github.com/chimu0510/VehKernel/issues/232); tickets #233 to #239, with the hardware check in #239.

Until this spec is done, this file and its issue carry the same spec; update both in the same edit.

## Problem Statement

Vehkernel runs real-time estimation, low-level control and safety on the MCU, and navigation with pluggable sensors on the companion computer (spec 0018). Bringing up a new or rebuilt vehicle still depends on hand-editing parameters and ad-hoc scripts:

- **Accelerometer and gyroscope calibration parameters do not exist in firmware.** `drivers/cal/` holds only magnetometer parameters (`CAL_MAG_*`); IMU bias and scale cannot be fitted or persisted, and `tools/log/accel_check.py` only inspects logs offline.
- **Magnetometer and remote-control calibration have no guided runtime workflow.** Fitting `CAL_MAG_*` requires recording a ULog and running `tools/log/mag_cal.py` manually, and remote control has no per-channel `RCn_{MIN,TRIM,MAX,REV,DZ}` or function-mapping parameters.
- **Motor side, direction and encoder polarity are error-prone to wire.** Swapped left/right outputs (`WHL_*_OUT`), inverted motor polarity (`MOTn_REV`) or inverted encoder channels (`MOTn_ENC_REV`) are easy to miss; running closed-loop wheel speed control before `MOTn_ENC_REV` is verified causes positive-feedback runaway.
- **External sensor poses in `vehicle.toml` are measured by hand.** Camera tilt/height and LiDAR yaw or inverted mounting (`roll = 180 deg`) directly corrupt SLAM maps and Nav2 costmaps if entered wrongly.
- **No dependency locking exists across calibration steps.** Changing `SENS_BOARD_ROT` or re-running IMU calibration silently leaves downstream magnetometer, motor and sensor-extrinsic calibrations stale.

ADR-0001 keeps heavy fitting and workflow orchestration off the MCU. ADR-0030 defines the architecture: a dependency-locked host/companion calibration engine (`vehkernel_calibrate`) over MCU real-time primitives, fingerprint-based stale invalidation, configurable `COM_ARM_CHECK` bits, a bounded open-loop `actuator_pulse` primitive, and a UI-ready event/action core with an interactive CLI first.

## Solution

Deliver the nineteenth milestone in three vertical phases under one unified calibration architecture (ADR-0030):

- **Phase 1 — Core DAG engine, MCU IMU/RC calibration and Bridge exposure**:
  - Firmware adds `CAL_ACC_*`, `CAL_GYR_*`, calibration fingerprint parameters (`CAL_*_FP`), per-channel `RCn_*` and `RC_MAP_*` parameters, and configurable `COM_ARM_CHECK` bits (`CAL_IMU`, `CAL_MAG`, `CAL_MOT`, `CAL_RC`).
  - `vehkernel_bridge` exposes MCU parameters (ADR-0012) and raw calibration telemetry (`/vehkernel/mag`, `/vehkernel/wheel_encoders`, `/vehkernel/manual_control_input`).
  - `vehkernel_calibrate` delivers the pure-Python dependency DAG, fingerprint invalidation, structured UI-ready session API, dual transports (`Ros2BridgeTransport` and `DirectLinkTransport`), interactive CLI (`vk_calibrate`), and Phase 1 routines: `gyro_bias` (auto), `accel_6face` (human-assisted), `mag_3d` (human-assisted) and `radio_rc` (human-assisted).
- **Phase 2 — Dual-mode motor side, direction and encoder identification**:
  - Firmware adds a bounded open-loop `actuator_pulse` primitive (single output, duty and duration capped, `TEST` mode only, E-stop/RC/disarm/timeout cutoff) and Bridge exposes it as a ROS2 service.
  - `vehkernel_calibrate` adds `motor_id` supporting both **Floor Auto-Identification** (open-loop pulse + calibrated IMU `a_x` and `omega_z`, optionally boosted by 2D LiDAR scan matching, with operator confirmation) and **Bench Calibration** (wheels lifted off the ground, operator confirms side and spin, encoder polarity auto-verified).
- **Phase 3 — Companion external sensor extrinsics (LiDAR & RGB-D)**:
  - `vehkernel_calibrate` adds `rgbd_tilt_height` (fully automatic RANSAC floor plane fit against calibrated IMU gravity), `lidar_orientation` (semi-automatic spin check for inverted mounting + straight-motion yaw solver), and `rgbd_yaw` (wall alignment against LiDAR), writing validated poses atomically back to `vehicle.toml`.

## User Stories

1. As a vehicle operator, I want a guided interactive calibration CLI (`vk_calibrate`) that shows which steps are `VALID`, `READY`, `LOCKED` or `STALE`, so that I always calibrate in a valid physical order.
2. As a vehicle operator, I want changing `SENS_BOARD_ROT` or re-calibrating the IMU to automatically lock or mark downstream steps `STALE`, so that stale calibrations cannot silently corrupt control or navigation.
3. As a vehicle operator, I want configurable `COM_ARM_CHECK` bits in the MCU to warn or block arming when required calibrations are missing or stale, while letting SITL and bench development choose which bits to enforce.
4. As a vehicle operator, I want automatic stationary gyroscope bias calibration, guided 6-face accelerometer calibration, live 3D magnetometer ellipsoid calibration with octant coverage feedback, and guided radio stick/switch calibration.
5. As a vehicle operator, I want to identify motor side (`WHL_*_OUT`), motor direction (`MOTn_REV`) and encoder polarity (`MOTn_ENC_REV`) either automatically on a flat floor using calibrated IMU (and optional LiDAR) impulses or safely on a bench with wheels lifted, without risking inverted-encoder PID runaway.
6. As a vehicle integrator, I want RGB-D camera roll, pitch and mounting height calibrated automatically from the floor plane and LiDAR yaw/upside-down orientation verified from motion, writing the updated pose directly into `vehicle.toml` with backup and validation.
7. As a developer, I want the calibration DAG, math solvers and session event/action contract to live in pure Python without ROS2 imports, so that unit tests run fast in the development container and a future Web UI or RViz2 panel can attach without rewriting calibration logic.

## Implementation Decisions

- **Dependency DAG and fingerprinting (ADR-0030)**:
  - Steps and required dependencies:
    - `L0`: `board_orientation` (`SENS_BOARD_ROT`), `frame_geometry` (`FRAME_TYPE`, `WHL_RADIUS`, `WHL_TRACK`).
    - `L1`: `gyro_bias` (depends on `board_orientation`), `accel_6face` (`board_orientation`), `mag_3d` (`board_orientation`), `radio_rc` (independent).
    - `L2`: `motor_id` (depends on `board_orientation`, `frame_geometry`, `gyro_bias`, `accel_6face`; recommends `mag_3d`).
    - `L3`: `rgbd_tilt_height` (`accel_6face`), `lidar_orientation` (`gyro_bias`, `motor_id`), `rgbd_yaw` (`rgbd_tilt_height`, `lidar_orientation`).
  - Five step states: `UNSET`, `LOCKED`, `READY`, `STALE`, `VALID`. The engine enforces hard locks on `LOCKED` steps; re-running an upstream step changes its 31-bit non-zero FNV-1a fingerprint and immediately marks downstream steps `STALE`.
  - MCU stores `CAL_GYR_FP`, `CAL_ACC_FP`, `CAL_MAG_FP`, `CAL_MOT_FP`, `CAL_RC_FP` (`INT32`, `0` = uncalibrated). Companion stores L3 fingerprints and quality reports under `~/.local/share/vehkernel/calibration/<vehicle>.toml`.
- **Firmware parameters (`ADR-0012`, <= 16 chars)**:
  - `drivers/cal/params.toml` (`CAL`): `CAL_ACC_{X,Y,Z}OFF`, `CAL_ACC_{X,Y,Z}SCALE`, `CAL_GYR_{X,Y,Z}OFF`, `CAL_{GYR,ACC,MAG,MOT,RC}_FP`. Applied in body frame as `y_cal = S * (y_raw - b)`. During active calibration, the engine temporarily zeros the active sensor's `CAL_*` in RAM without saving to Flash, restoring prior values on abort.
  - `modules/remote_control/input/params.toml` (`RC`): `RC{1..6}_{MIN,TRIM,MAX,REV,DZ}` and `RC_MAP_{THROTTLE,YAW,MODE,ARM,ESTOP}`, working identically for current `USB_GAMEPAD` and future PWM/SBUS receivers.
  - `modules/commander/params.toml` (`COM_ARM_CHECK`): bit 0 `ACT_POWER` (default 1), bit 1 `CAL_IMU` (default 0), bit 2 `CAL_MAG` (default 0), bit 3 `CAL_MOT` (default 0), bit 4 `CAL_RC` (default 0).
- **Bounded open-loop `actuator_pulse` primitive**:
  - New Link message `actuator_pulse.msg` (`output_index`, `duty`, `duration_ms`, `sequence`), accepted only in `TEST` mode while armed and E-stop released.
  - MCU clamps `|duty| <= min(MOT_OUT_MAX, 0.25)` and `duration_ms` to `[50, 600]` ms, drives only the requested output (all others forced to `0.0`), ignores duplicate `sequence` values, and cuts off immediately on timer expiry, E-stop, RC `MANUAL` takeover, mode exit, disarm or `COM_SP_TIMEOUT`.
- **Bridge exposure (`ADR-0012`, `ADR-0027`)**:
  - `vehkernel_bridge` declares MCU parameters as ROS2 parameters on handshake (with validation/rejection forwarded from the MCU) and publishes `/vehkernel/mag` (`sensor_msgs/MagneticField`), `/vehkernel/wheel_encoders` (`sensor_msgs/JointState` or custom message) and `/vehkernel/manual_control_input`, plus a ROS2 service for `actuator_pulse`.
- **Calibration package (`vehkernel_calibrate`)**:
  - Core modules (`dag.py`, `session.py`, `math_imu.py`, `math_mag.py`, `math_motor.py`, `math_extrinsics.py`, `profile_io.py`) are pure Python with zero ROS2 imports.
  - `CalibrationSession` communicates through typed JSON-serializable events and actions so a future Web UI or RViz2 plugin can attach without changing core logic.
  - Dual transport: `Ros2BridgeTransport` (default on companion/desktop when Bridge owns the serial Link) and `DirectLinkTransport` (over `vklink` when calibrating an MCU directly on a bench).
  - External sensor calibration writes updated `pose = { xyz, rpy_deg }` to `vehicle.toml` atomically after backing up the prior file and validating the output with `vehkernel_bringup.profile`.

## Testing Decisions

- **Seam A: pure-Python core DAG & math solvers (L1, pytest, devcontainer, no ROS2).** Dependency locking and cascading `STALE` invalidation; synthetic noisy 6-face accelerometer LSQ, 3D magnetometer ellipsoid fit and octant coverage gates, RC min/trim/max/rev/map solver, motor impulse classifier across all four side/direction quadrants + inverted encoder + 4WD pairs + weak-signal rejection, RANSAC floor plane fit, LiDAR upside-down and yaw motion solver, RGB-D vs LiDAR wall yaw alignment, and atomic `vehicle.toml` pose round-trip.
- **Seam B: firmware primitives (L1, C++ GoogleTest, devcontainer).** `CAL_ACC_*` and `CAL_GYR_*` body-frame application, `RCn_*` channel scaling and mapping, `COM_ARM_CHECK` fingerprint bitmask enforcement, and `actuator_pulse` safety clamps (duty cap, duration cap, single-output isolation, E-stop/disarm/timeout cutoff, duplicate sequence rejection).
- **Seam C: SITL + Bridge end-to-end (L3/L5).** Automated calibration session against SITL exercising gyro bias, simulated 6-face accelerometer, simulated motor pulses (side, direction and encoder polarity), and `COM_ARM_CHECK` rejecting arming before calibration and passing after.
- **Seam D: hardware check (L4, manual, `ready-for-human`).** Full P1 -> P2 -> P3 calibration on C50C V1.1 + Raspberry Pi 5 + LSLiDAR N10P + Orbbec Astra S in both Bench and Floor Auto-ID modes, verifying RViz2 floor alignment, LiDAR wall alignment, and stale invalidation on `SENS_BOARD_ROT` change. Results recorded without private site data.

## Out of Scope

- Web UI or RViz2 calibration panel frontend (the session event/action contract prepares for it, while CLI is the deliverable UI in this spec).
- Full 3x3 off-diagonal soft-iron magnetometer matrix beyond axis-aligned `CAL_MAG_*SCALE` (deferred unless field testing shows >5% residual).
- Camera intrinsic calibration (focal length / distortion; Astra S factory intrinsics are used as-is) and hand-eye `x, y` lever-arm estimation beyond `vehicle.toml` tape measurements.
- Thermal IMU calibration curves and continuous online runtime calibration.
- PWM/SBUS hardware RC receiver drivers themselves (only the shared `RCn_*` / `RC_MAP_*` calibration parameters and `USB_GAMEPAD` integration are in scope here).
