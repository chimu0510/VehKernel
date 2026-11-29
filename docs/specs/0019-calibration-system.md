# Spec 0019: Guided calibration with dependency locking

**Status**: in progress. Issue: [#232](https://github.com/chimu0510/VehKernel/issues/232); tickets #233 to #243, with the hardware check in #239.

Until this spec is done, this file and its issue carry the same spec; update both in the same edit.

## Problem Statement

Vehkernel runs real-time estimation, low-level control and safety on the MCU, and navigation with pluggable sensors on the companion computer (spec 0018). Bringing up a new or rebuilt vehicle still depends on hand-editing parameters and ad-hoc scripts:

- **Accelerometer and gyroscope calibration parameters do not exist in firmware.** `drivers/cal/` holds only magnetometer parameters (`CAL_MAG_*`); IMU bias and scale cannot be fitted or persisted, and `tools/log/accel_check.py` only inspects logs offline. #187 measured a repeatable accelerometer z offset of about -0.30 m/s² and a z scale about 1 % high on the C50C V1.1.
- **The board's alignment to the body is only whole rotations.** `SENS_BOARD_ROT` was once set wrong and found only from a pitch reading (#155), and a mounting error below 45° stays in roll and pitch: #188 measured the board's x axis about 0.3° off.
- **Magnetometer and remote-control calibration have no guided runtime workflow.** Fitting `CAL_MAG_*` requires recording a ULog and running `tools/log/mag_cal.py` manually, and the remote control's stick mapping and centres are fixed in code (`sticks[1]` to forward speed, `sticks[2]` to yaw rate, one `MAN_DEADZONE`).
- **Motor side, direction and encoder polarity are error-prone to wire.** Swapped left/right outputs (`WHL_*_OUT`), inverted motor polarity (`MOTn_REV`) or inverted encoder channels (`MOTn_ENC_REV`) are easy to miss; running closed-loop wheel speed control before `MOTn_ENC_REV` is verified causes positive-feedback runaway.
- **External sensor poses in the vehicle profile are measured by hand.** Camera tilt/height and LiDAR yaw or inverted mounting (`roll = 180 deg`) directly corrupt SLAM maps and Nav2 costmaps if entered wrongly.
- **No dependency locking exists across calibration steps.** Changing `SENS_BOARD_ROT` or re-running IMU calibration silently leaves downstream magnetometer, motor and sensor-extrinsic calibrations stale.

ADR-0001 keeps heavy fitting and workflow orchestration off the MCU. ADR-0030 defines the architecture: a dependency-locked host/companion calibration engine (`vehkernel_calibrate`) over MCU real-time primitives, fingerprints the MCU recomputes from its parameters, configurable `COM_ARM_CHECK` bits, a bounded open-loop actuator pulse, and a UI-ready event/action core with an interactive CLI first.

## Solution

Deliver the nineteenth milestone in three vertical phases under one unified calibration architecture (ADR-0030):

- **Phase 1 — Core DAG engine, MCU IMU/RC calibration and Bridge exposure**:
  - Firmware adds `CAL_ACC_*`, `CAL_GYR_*`, the fine trim `SENS_TRIM_*`, calibration fingerprint parameters (`CAL_*_FP`) recomputed and checked by the commander, per-stick `RCn_*` and `RC_MAP_*` parameters, and configurable `COM_ARM_CHECK` bits (`CAL_IMU`, `CAL_MAG`, `CAL_MOT`, `CAL_RC`).
  - `vehkernel_bridge` exposes MCU parameters (ADR-0012) and raw calibration telemetry (`/vehkernel/mag`, `/vehkernel/wheel_encoders`, `/vehkernel/manual_control_input`).
  - SITL gains injectable IMU errors, scripted still poses and wiring faults, so every routine is tested end to end without hardware.
  - `vehkernel_calibrate` delivers the pure-Python dependency DAG, fingerprints, structured UI-ready session API, dual transports (`Ros2BridgeTransport` and `DirectLinkTransport`), interactive CLI (`vk_calibrate`), and Phase 1 routines: `gyro_bias` (auto), `accel_6face` (human-assisted, with a checked reduced pose set), `board_alignment` (human-assisted), `mag_3d` (human-assisted) and `radio_rc` (human-assisted).
- **Phase 2 — Dual-mode motor side, direction and encoder identification**:
  - Firmware adds a bounded open-loop `actuator_pulse` setpoint (single output, duty and duration capped, `TEST` mode only, from the source in control, E-stop/RC/disarm cutoff) and Bridge exposes it as a ROS2 service.
  - `vehkernel_calibrate` adds `motor_id` supporting both **Floor Auto-Identification** (open-loop pulse + calibrated IMU `a_x` and `omega_z`, optionally boosted by 2D LiDAR scan matching, with a confidence gate and operator confirmation) and **Bench Calibration** (wheels lifted off the ground, operator confirms side and spin, encoder polarity auto-verified).
- **Phase 3 — Companion external sensor extrinsics (LiDAR & RGB-D)**:
  - `vehkernel_calibrate` adds `rgbd_tilt_height` (fully automatic RANSAC floor plane fit against calibrated IMU gravity), `lidar_orientation` (semi-automatic spin check for inverted mounting + straight-motion yaw solver), and `rgbd_yaw` (wall alignment against LiDAR), writing validated poses atomically into the user's copy of the vehicle profile.

## User Stories

1. As a vehicle operator, I want a guided interactive calibration CLI (`vk_calibrate`) that shows which steps are `VALID`, `READY`, `LOCKED` or `STALE`, so that I always calibrate in a valid physical order.
2. As a vehicle operator, I want changing `SENS_BOARD_ROT` or re-calibrating the IMU to automatically lock or mark downstream steps `STALE`, even when I changed the parameter outside the wizard, so that stale calibrations cannot silently corrupt control or navigation.
3. As a vehicle operator, I want configurable `COM_ARM_CHECK` bits in the MCU to block arming when required calibrations are missing or stale, while letting SITL and bench development choose which bits to enforce.
4. As a vehicle operator, I want automatic stationary gyroscope bias calibration, guided accelerometer calibration that refuses a badly conditioned pose set, a level and nose-down board alignment, live 3D magnetometer ellipsoid calibration with octant coverage feedback, and guided stick calibration.
5. As a vehicle operator, I want an aborted or crashed calibration to leave the MCU's calibration exactly as it was, so that a dropped SSH session never leaves the vehicle uncalibrated.
6. As a vehicle operator, I want to identify motor side (`WHL_*_OUT`), motor direction (`MOTn_REV`) and encoder polarity (`MOTn_ENC_REV`) either automatically on a flat floor using calibrated IMU (and optional LiDAR) impulses or safely on a bench with wheels lifted, without risking inverted-encoder PID runaway, and to be sent to the bench when the floor signal is too weak to trust.
7. As a vehicle integrator, I want RGB-D camera roll, pitch and mounting height calibrated automatically from the floor plane and LiDAR yaw/upside-down orientation verified from motion, written into my own copy of the vehicle profile with backup and validation, so that my repository checkout stays clean.
8. As a developer, I want the calibration DAG, math solvers and session event/action contract to live in pure Python without ROS2 imports, so that unit tests run fast in the development container and a future Web UI or RViz2 panel can attach without rewriting calibration logic.
9. As a developer, I want SITL to simulate IMU errors, still poses and miswired motors, so that every routine is checked end to end in CI.

## Implementation Decisions

- **Dependency DAG and fingerprints (ADR-0030)**:
  - Steps and required dependencies:
    - `L0`: `board_orientation` (`SENS_BOARD_ROT`), `frame_geometry` (`FRAME_TYPE`, `WHL_RADIUS`, `WHL_TRACK`).
    - `L1`: `gyro_bias` (depends on `board_orientation`), `accel_6face` (`board_orientation`), `mag_3d` (`board_orientation`), `radio_rc` (independent).
    - `L2`: `board_alignment` (`accel_6face`), `motor_id` (depends on `board_orientation`, `frame_geometry`, `gyro_bias`, `accel_6face`; recommends `board_alignment` and `mag_3d`).
    - `L3`: `rgbd_tilt_height` (`board_alignment`), `lidar_orientation` (`gyro_bias`, `motor_id`), `rgbd_yaw` (`rgbd_tilt_height`, `lidar_orientation`).
  - Five step states: `UNSET`, `LOCKED`, `READY`, `STALE`, `VALID`. The engine enforces hard locks on `LOCKED` steps; re-running an upstream step changes its fingerprint and immediately marks downstream steps `STALE`.
  - Fingerprint inputs and encoding are ADR-0030's: per step, its result parameters, its frame parameters and its upstream fingerprints, sorted and encoded little-endian, 32-bit FNV-1a masked to 31 bits, 0 mapped to 1. The test vectors live in `drivers/cal/fingerprint_vectors.toml`, read by the firmware's GoogleTest (through the generator or a test fixture) and by `vehkernel_calibrate`'s pytest.
  - MCU stores `CAL_GYR_FP`, `CAL_ACC_FP`, `CAL_TRIM_FP`, `CAL_MAG_FP`, `CAL_MOT_FP`, `CAL_RC_FP` (`INT32`, `0` = uncalibrated). The commander recomputes them at boot and on each `parameter_update` touching an input, and reports each check's state in `arming_checks`. Companion stores L3 fingerprints and quality reports under `~/.local/share/vehkernel/calibration/<vehicle>.toml`.
- **Firmware parameters (`ADR-0012`, <= 16 chars)**:
  - `drivers/cal/params.toml` (`CAL`): `CAL_ACC_{X,Y,Z}OFF`, `CAL_ACC_{X,Y,Z}SCALE`, `CAL_GYR_{X,Y,Z}OFF`, `CAL_{GYR,ACC,TRIM,MAG,MOT,RC}_FP`. Scales have ranges bounded away from 0 (0.5 to 2.0), so the host can invert them.
  - `drivers/params.toml` (`SENS`): `SENS_TRIM_ROLL`, `SENS_TRIM_PITCH`, `SENS_TRIM_YAW` (degrees, ±10).
  - Frame chain (ADR-0030): mounting rotation, `SENS_BOARD_ROT`, then `y_cal = S * (y_raw - b)` with `CAL_ACC_*`, `CAL_GYR_*` or `CAL_MAG_*` (the latter unchanged from today), then the trim rotation; the result is `imu_sample` and `magnetometer_sample` in the body frame as before.
  - **No calibration state changes on the MCU during a step**: the engine reads the current `CAL_*` and `SENS_TRIM_*` at the start of each step and inverts them on the host to recover board-frame raw samples; it writes the new values and the fingerprint only when the step commits.
  - `modules/remote_control/params.toml` (`RC`): `RC{1..4}_{MIN,TRIM,MAX,REV}` for the four stick axes of `manual_control_input.sticks` (normalised to -1..1 around `TRIM` after calibration, before the dead zone), and `RC_MAP_VX` and `RC_MAP_YAW` (which axis drives forward speed and yaw rate, defaulting to today's axes: 2, left stick y, and 3, right stick x). `MAN_DEADZONE` stays the single dead zone. Arming, mode and emergency stop stay on the gamepad buttons of spec 0010; remapping buttons, and channel counts beyond four, come with a PWM or SBUS receiver.
  - `modules/commander/params.toml` (`COM_ARM_CHECK`): bit 0 `ACT_POWER` (default 1), bit 1 `CAL_IMU` (default 0), bit 2 `CAL_MAG` (default 0), bit 3 `CAL_MOT` (default 0), bit 4 `CAL_RC` (default 0).
- **Accelerometer pose sets (#188)**: `accel_6face` fits offset and scale from six faces. A reduced set (for example level, right side down, nose down with `g` known and scale 1) is accepted only when its conditioning check passes: the solver computes the worst-axis offset sensitivity of the chosen poses and refuses the set, naming the pose to add, above a threshold set from #187's data. `board_alignment` takes the level and nose-down poses after `accel_6face`, computes the board-to-body rotation by TRIAD (level gives body z, nose down gives body x), and writes the part beyond `SENS_BOARD_ROT` to `SENS_TRIM_*`; a residual above 45° means `SENS_BOARD_ROT` is wrong, and the step names the whole rotation to set instead. Absolute heading stays with the magnetometer.
- **Bounded open-loop `actuator_pulse` setpoint (ADR-0005, ADR-0013, ADR-0030)**:
  - New Link message `actuator_pulse.msg` (`output_index`, `duty`, `duration_ms`, `sequence`), a direct-actuator setpoint through setpoint arbitration: accepted only in `TEST` mode, only from the source in control, while armed and E-stop released. It drives the output's duty directly, bypassing the wheel speed loop and the vehicle model.
  - MCU clamps `|duty| <= min(MOT_OUT_MAX, 0.25)` and `duration_ms` to `[50, 600]` ms, drives only the requested output (all others forced to `0.0`), ignores duplicate `sequence` values, and cuts off immediately on timer expiry, E-stop, RC `MANUAL` takeover, mode exit or disarm.
  - A running pulse counts as a fresh, non-idle setpoint: `COM_SP_TIMEOUT` and `COM_DISARM_IDLE` run from the pulse's end, so a 600 ms pulse is not cut by the 0.5 s setpoint timeout.
- **Floor Auto-Identification confidence**: side and polarity come from the signs of both `a_x` and `omega_z` (right forward and left backward share `omega_z`'s sign), the encoder polarity from the encoder delta against the inferred spin. Each pulse's result has a confidence from the integrated `a_x` and `omega_z` against their stationary noise; below the threshold, or when the forward and return pulses disagree, the step does not commit and offers Bench Calibration.
- **Bridge exposure (`ADR-0012`, `ADR-0027`)**:
  - `vehkernel_bridge` declares MCU parameters as ROS2 parameters on handshake (with validation/rejection forwarded from the MCU) and publishes `/vehkernel/mag` (`sensor_msgs/MagneticField`), `/vehkernel/wheel_encoders` (`sensor_msgs/JointState`, position and velocity per output) and `/vehkernel/manual_control_input` (`vehkernel_msgs/ManualControlInput`), plus a ROS2 service for `actuator_pulse`. The three topics are already sent over the Link; this spec forwards them.
- **SITL support (ADR-0018)**: `sitl_main` gains options beside today's `--mag-offset`, `--mag-scale` and `--reversed-motor`: `--accel-offset`, `--accel-scale`, `--gyro-offset` (board-frame IMU errors), `--board-tilt` (a small mounting rotation for `board_alignment`), `--swapped-outputs` and `--reversed-encoder` (wiring faults), and a `--motion still_poses` mode whose pose is commanded at runtime over a new simulator-control UDP port beside the Link's, so a test walks the vehicle through six faces in one run. The planar ground vehicle model is unchanged for driving.
- **Calibration package (`vehkernel_calibrate`)**:
  - Core modules (`dag.py`, `fingerprint.py`, `session.py`, `math_imu.py`, `math_mag.py`, `math_rc.py`, `math_motor.py`, `math_extrinsics.py`, `profile_io.py`) are pure Python, standard library only, with zero ROS2 imports.
  - `CalibrationSession` communicates through typed JSON-serializable events and actions so a future Web UI or RViz2 plugin can attach without changing core logic.
  - Dual transport: `Ros2BridgeTransport` (default on companion/desktop when Bridge owns the serial Link) and `DirectLinkTransport` (over `vklink` when calibrating an MCU directly on a bench).
- **Vehicle profile writes (ADR-0029, ADR-0030)**: `vehkernel_bringup` resolves a vehicle name in `~/.config/vehkernel/vehicles/` before its shipped `vehicles/`. When the active profile is a shipped one, the first extrinsic step copies it there and tells the operator. `profile_io.py` replaces only the named sensor's one-line `pose = { xyz = [..], rpy_deg = [..] }`, keeps the rest of the file byte for byte, writes `<name>.toml.bak`, validates the result with `vehkernel_bringup.profile`, then renames atomically.
- **Docs and ADRs**: a calibration guide (`docs/guide/calibration.md`) with the bring-up order and when to use Bench or Floor mode. ADR-0005 (the pulse as a direct-actuator setpoint and its timeout rule), ADR-0012 (fingerprint parameters, ROS2 parameter mapping now built), ADR-0013 (the pulse bypasses the vehicle model), ADR-0014 (the frame chain with the trim), ADR-0018 (SITL calibration options), ADR-0027 (the new topics and services) and ADR-0029 (the user profile directory) are updated in place, with `GLOSSARY.md` (`Board Frame`, `Board Trim`).

## Testing Decisions

- **Seam A: pure-Python core DAG & math solvers (L1, pytest, devcontainer, no ROS2).** Dependency locking and cascading `STALE` invalidation; fingerprints against the shared test vectors; host-side inversion of the current calibration; synthetic noisy six-face accelerometer least squares and the reduced-set conditioning check refusing bad pose sets (with #187's two six-face sets as fixtures); TRIAD board alignment and the >45° `SENS_BOARD_ROT` diagnosis; 3D magnetometer ellipsoid fit and octant coverage gates; RC min/trim/max/rev/map solver; motor impulse classifier across all four side/direction quadrants + inverted encoder + 4WD pairs + weak-signal and disagreement rejection; RANSAC floor plane fit; LiDAR upside-down and yaw motion solver; RGB-D vs LiDAR wall yaw alignment; pose-line rewrite preserving every other byte, refusing a multi-line pose, and copying a shipped profile to the user directory.
- **Seam B: firmware primitives (L1, C++ GoogleTest, devcontainer).** `CAL_ACC_*`, `CAL_GYR_*` and trim application in the frame chain order; fingerprint recomputation against the shared test vectors and `COM_ARM_CHECK` failing on 0, on a changed input and passing after the matching fingerprint is written; `RCn_*` axis scaling and `RC_MAP_*`; `actuator_pulse` arbitration (refused outside `TEST`, from a source not in control, disarmed or E-stopped) and safety clamps (duty cap, duration cap, single-output isolation, cutoffs, duplicate sequence rejection), and a 600 ms pulse not tripping `COM_SP_TIMEOUT` while the timeout still trips after it ends.
- **Seam C: SITL + Bridge end-to-end (L3/L5).** Automated sessions against SITL with injected errors: gyro bias recovers `--gyro-offset`; six faces through `still_poses` recover `--accel-offset`/`--accel-scale`; `board_alignment` recovers `--board-tilt`; motor pulses identify `--swapped-outputs`, `--reversed-motor` and `--reversed-encoder`; `COM_ARM_CHECK` rejects arming before calibration, passes after, and rejects again after `SENS_BOARD_ROT` is changed through the parameter service; killing the session mid-step leaves every `CAL_*` unchanged.
- **Seam D: hardware check (L4, manual, `ready-for-human`).** Full P1 -> P2 -> P3 calibration on C50C V1.1 + Raspberry Pi 5 + LSLiDAR N10P + Orbbec Astra S in both Bench and Floor Auto-ID modes, comparing the accelerometer result with #187's sets, verifying RViz2 floor alignment, LiDAR wall alignment, and stale invalidation on `SENS_BOARD_ROT` change. Results recorded without private site data.
- **Prior art**: `tools/log/mag_cal.py` (ellipsoid fit from a ULog) and `tools/log/accel_check.py`; #187's six-face data and #188's pose analysis; `sitl_main`'s `--mag-offset` and `--reversed-motor`; `test/sitl/` checks over `vklink`; `vehkernel_bringup.profile` for validating profiles.

## Out of Scope

- Web UI or RViz2 calibration panel frontend (the session event/action contract prepares for it, while CLI is the deliverable UI in this spec).
- Full 3x3 off-diagonal soft-iron magnetometer matrix beyond axis-aligned `CAL_MAG_*SCALE` (deferred unless field testing shows >5% residual).
- Camera intrinsic calibration (focal length / distortion; Astra S factory intrinsics are used as-is) and hand-eye `x, y` lever-arm estimation beyond vehicle profile tape measurements.
- Thermal IMU calibration curves and continuous online runtime calibration; the EKF keeps estimating gyroscope bias online (`EKF_GYR_B_NOISE`), and `gyro_bias` mainly helps the Mahony estimator and the first seconds after boot.
- PWM/SBUS hardware RC receiver drivers, button remapping and more than four RC axes.

## Further Notes

- #188 is covered by `accel_6face`'s reduced pose sets and `board_alignment`, and closes with this spec.
- Floor Auto-Identification on a skid-steered vehicle depends on how the motor drivers hold the undriven side (brake or coast); the hardware check records which, and the confidence gate keeps a weak result from committing either way.
- The fingerprint encoding is an interface between firmware and tools; a change to it is a parameter set change (ADR-0012).
