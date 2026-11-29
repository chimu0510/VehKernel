# Calibration is orchestrated by a host/companion dependency-locked engine over MCU real-time primitives, with fingerprint invalidation and configurable arming checks

Vehkernel keeps real-time estimation, low-level control and safety on the MCU, and navigation with pluggable sensors on the companion computer (ADR-0001, ADR-0029). Bringing up a vehicle requires calibrating both MCU-owned devices (gyroscope bias, 6-face accelerometer offset and scale, 3D magnetometer hard/soft-iron parameters, remote-control channel bounds and mapping, motor side/direction and encoder polarity) and companion-owned perception extrinsics (RGB-D camera tilt and height, LiDAR yaw and inverted-mount check, RGB-D yaw alignment in `vehicle.toml`). Running these steps out of order or leaving downstream calibrations stale after changing `SENS_BOARD_ROT` or re-calibrating the IMU silently breaks estimation, control and SLAM.

**Responsibility split (ADR-0001).** The MCU owns only real-time calibration application (`CAL_ACC_*`, `CAL_GYR_*`, `CAL_MAG_*`, `RCn_*`, `RC_MAP_*`, `MOTn_*`, `WHL_*`), Flash persistence (ADR-0012, ADR-0020), $O(1)$ calibration fingerprint validation in `COM_ARM_CHECK`, and a bounded open-loop `actuator_pulse` primitive. All nonlinear fitting (6-face accelerometer least squares, 3D magnetometer ellipsoid fit, RANSAC floor plane fitting, 2D scan matching), dependency graph orchestration and operator prompts live off the MCU in `vehkernel_calibrate`.

**Dependency-locked calibration graph.** Every calibration step belongs to a directed acyclic graph (DAG) with explicit upstream dependencies and one of five states: `UNSET`, `LOCKED`, `READY`, `STALE` or `VALID`:

- `L0`: `board_orientation` (`SENS_BOARD_ROT`), `frame_geometry` (`FRAME_TYPE`, `WHL_RADIUS`, `WHL_TRACK`).
- `L1`: `gyro_bias` (auto, stationary), `accel_6face` (human-assisted 6-face + optional level), `mag_3d` (human-assisted 3D rotation), `radio_rc` (human-assisted stick and switch sweep).
- `L2`: `motor_id` (requires `board_orientation`, `frame_geometry`, `gyro_bias`, `accel_6face`; recommends `mag_3d`).
- `L3`: `rgbd_tilt_height` (auto RANSAC floor plane, requires `accel_6face`), `lidar_orientation` (semi-auto spin and straight-motion check, requires `gyro_bias`, `motor_id`), `rgbd_yaw` (requires `rgbd_tilt_height`, `lidar_orientation`).

The engine hard-locks any step whose state is `LOCKED` and reports the missing upstream step(s). Re-running or modifying an upstream step changes its 31-bit non-zero FNV-1a **calibration fingerprint**, immediately marking every downstream dependent step `STALE`.

**Persistence and configurable arming enforcement.** MCU-side calibration fingerprints are stored as standard `INT32` parameters (`CAL_GYR_FP`, `CAL_ACC_FP`, `CAL_MAG_FP`, `CAL_MOT_FP`, `CAL_RC_FP`, `0` meaning uncalibrated) under the `CAL` prefix (ADR-0012). `COM_ARM_CHECK` gains configurable bits (`CAL_IMU`, `CAL_MAG`, `CAL_MOT`, `CAL_RC`, defaulting to `0` so SITL and bench bring-up stay unblocked unless enabled by vehicle configuration). Companion-side L3 fingerprints and quality reports live under `~/.local/share/vehkernel/calibration/<vehicle>.toml`, linked to the active `vehicle.toml` poses and upstream MCU fingerprints.

**Bounded open-loop actuator pulse primitive.** Identifying motor side, motor polarity (`MOTn_REV`) and encoder polarity (`MOTn_ENC_REV`) before encoder wiring is verified cannot use closed-loop `actuator_setpoint.wheel_speed`, because an inverted encoder turns wheel speed PID into positive-feedback runaway. Instead, the MCU adds `actuator_pulse.msg` (`output_index`, `duty`, `duration_ms`, `sequence`), accepted only in `TEST` mode while armed with emergency stop released. The MCU enforces `|duty| <= min(MOT_OUT_MAX, 0.25)`, `50 <= duration_ms <= 600`, single-output isolation (all other outputs forced to `0.0`), duplicate-sequence suppression, and immediate cutoff on hardware timer expiry, emergency stop, remote-control `MANUAL` takeover, mode exit, disarm or `COM_SP_TIMEOUT`.

**Dual-mode motor identification.** `motor_id` supports two operator modes:

- **Floor Auto-Identification**: on a flat clear floor, a short open-loop pulse (followed by a return pulse) produces calibrated body-frame forward impulse (`a_x`) and yaw displacement (`omega_z`), optionally reinforced by 2D LiDAR scan matching, uniquely separating left/right side from forward/backward spin while automatically checking `MOTn_ENC_REV` from encoder delta sign. On `SKID_4WD`, left and right pairs are partitioned automatically with a quick visual front/rear confirmation before committing.
- **Bench Calibration**: with wheels lifted safely off the ground, the operator confirms side and spin direction for each gentle pulse while `MOTn_ENC_REV` and encoder presence are verified automatically.

**Pure-Python UI-ready engine and dual transports.** `vehkernel_calibrate/core/` contains the DAG, fingerprinting, math solvers, `vehicle.toml` pose writer and event/action `CalibrationSession` with zero ROS2 imports, so unit tests run in the development container. An interactive terminal CLI (`vk_calibrate`) is the first frontend; a future Web UI or RViz2 panel attaches to the same typed JSON-serializable event/action contract without changing calibration logic. Two transports back the engine: `Ros2BridgeTransport` (talking through `vehkernel_bridge` per ADR-0012 and ADR-0027 so nothing contends for the serial Link) and `DirectLinkTransport` (over `vklink` for MCU-only bench calibration).

## Considered Options

- **Running nonlinear calibration solvers on the MCU**: rejected (ADR-0001). Six-face least squares, 3D ellipsoid fitting, RANSAC floor planes and scan matching belong on the host or companion computer, keeping firmware deterministic and small.
- **Using existing closed-loop `actuator_setpoint.wheel_speed` for motor identification**: rejected. An inverted encoder (`MOTn_ENC_REV`) causes immediate positive-feedback runaway under closed-loop wheel speed control.
- **Unconditionally blocking arming in firmware when any calibration is unset**: rejected. SITL, CI and bench brings-up need to arm without physical magnetometer or floor motor calibration; `COM_ARM_CHECK` bitmask flags preserve safety for deployed vehicles while keeping development workflows unblocked.
- **Bypassing `vehkernel_bridge` to open `/dev/ttyACM0` directly during companion calibration**: rejected (ADR-0027). The Bridge owns the Link on the companion computer; exposing MCU parameters (ADR-0012) and calibration telemetry through the Bridge avoids serial port contention and serves future ROS2/Web frontends cleanly.
- **Building a Web UI first**: deferred. Shipping the pure-Python `CalibrationSession` event/action core with an interactive CLI first delivers full functionality over SSH immediately while keeping the Web UI / RViz2 attachment seam clean.

## Consequences

- `vehkernel_bridge` must implement ADR-0012's ROS2 parameter declaration and forwarding on handshake, plus raw calibration telemetry topics and the `actuator_pulse` service.
- Changing `SENS_BOARD_ROT`, `FRAME_TYPE`, `WHL_*_OUT`, `MOTn_REV` or `MOTn_ENC_REV` outside the wizard invalidates the matching `CAL_*_FP` check when `COM_ARM_CHECK` enables that bit, preventing silent miscalibration.
- External sensor calibration writes validated `pose` entries directly back into `vehicle.toml` (creating a backup first), so `vehkernel_bringup` immediately consumes calibrated poses on the next launch.
- Because `CAL_ACC_*` and `CAL_GYR_*` are applied in the body frame after `SENS_BOARD_ROT` (matching `CAL_MAG_*`), changing board orientation requires re-calibrating IMU and magnetometer.
