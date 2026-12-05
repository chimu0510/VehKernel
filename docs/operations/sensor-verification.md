# Sensor Extrinsic and Odometry Verification Guide

This guide is the single source of truth for the six-stage `vk_verify` field quality-assurance procedure validating sensor extrinsics, footprint boundaries, Local Odometry scale, and IMU attitude stability after calibration ([Vehicle Calibration](calibration.md), [ADR-0029](../adr/0029-vehicle-profile-and-pluggable-navigation.md), [ADR-0030](../adr/0030-guided-calibration-and-dependency-locking.md)).

Run this procedure with `vk_verify` after initial bring-up, after moving or remounting a sensor, after changing tire pressure, or before recording a milestone Hardware Check.

## Design Principle: Decouple Before Driving

Verification runs in six ordered stages so each observed residual isolates one physical parameter:

1. **Static Z / Roll / Pitch** — floor plane height and camera tilt (`base_height`, `front_camera` `z`, `roll`, `pitch`)
2. **Static X / Y / Yaw** — front-plane range and dual-distance lateral target alignment (`front_lidar.x`, `front_camera.x`, `front_camera.y`, `yaw`)
3. **Static Footprint** — four-edge clearance between physical chassis extremes and `footprint.polygon`
4. **Dynamic Straight Line** — loaded effective wheel radius (`WHL_RADIUS`) and left/right tire balance
5. **Dynamic In-Place Spin** — gyroscope heading scale, 2x-amplified LiDAR `x` offset, and IMU lever-arm tilt drift
6. **End-to-End Closed Loop** — SLAM wall accuracy and low-obstacle `voxel_layer` marking/clearing

## Field Equipment

- Measuring tape (at least 3 m)
- Masking tape for floor reference lines (start, 2.0–3.0 m mark, and spin centerline)
- One flat vertical cardboard box taller than 45 cm (visible to both the 2D LiDAR and the RGB-D camera)
- One narrow vertical target 8–12 cm wide and taller than 45 cm (a narrow box, column, or crisp vertical box corner — wide enough for >= 4 LiDAR beams at 1.8 m)
- One low obstacle box roughly 20–25 cm tall and >= 15 cm wide (below the 2D LiDAR scan plane to verify RGB-D `voxel_layer`)

## Launching `vk_verify`

Start the Bridge ([ROS2 Bridge](ros2-bridge.md)) and navigation/sensor drivers on the companion computer ([Navigation](navigation.md)).

> [!IMPORTANT]
> Always run `vk_verify` **on the companion computer**, not on a remote laptop. `/front_camera/points` uses `BEST_EFFORT` QoS and drops frames over Wi-Fi, and clicking **Commit** writes to the local machine's `~/.config/vehkernel/vehicles/<vehicle>.toml` rather than the companion's active profile.

Start `vk_verify` on the companion computer in either Web UI or terminal mode:

- **Web UI mode** (recommended for field testing from a laptop or phone browser):

  ```bash
  source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
  ros2 run vehkernel_calibrate vk_verify --web --vehicle wheeltec-4wd-diff --port 8765
  ```

  Open `http://<companion-ip>:8765` in a browser. The UI provides:
  - Panel 1: Side-view RGB-D floor plane canvas (0.4–2.2 m depth window), optimal pitch gauge (`0..+5 deg`), live bracket tilt guidance, `Near / Far Floor Z` readouts, and one-click **Commit Tilt / Height** (enabled only when floor inliers and RMS pass).
  - Panel 2: Aspect-locked 1:1 top-down 2D canvas overlaying the yellow footprint polygon, 2D LiDAR points, RGB-D LiDAR-height slice, red/cyan target crosshairs, search corridor guides, live `LiDAR / Cam Front X`, `Front dX`, `Target X / Y`, `Target dY`, color-coded four-edge footprint clearances (`-20..-10 mm` flush band vs `> 0 mm` protrusion), and one-click **Commit RGB-D Yaw**.
  - Panel 3: Zeroable Local Odometry distance/yaw tracker, `WHL_RADIUS` evaluator, IMU dynamic tilt monitor, and 3-stage guided **LiDAR Orientation** capture.
  - Header controls: `LIVE / STALE / OFFLINE` link status, **Pose** toggle (**Live TF** from `/tf_static` vs **Disk Profile** TOML, with an automatic mismatch warning banner whenever `/tf_static` differs from the saved TOML), **Freeze** (pause updates to inspect values), **Reload Profile**, and **Save Report**.

- **Live terminal CLI mode** (over SSH without a browser):

  ```bash
  ros2 run vehkernel_calibrate vk_verify --cli --vehicle wheeltec-4wd-diff
  ```

  Single-key controls: `[f]` commit RGB-D floor tilt/height, `[y]` commit RGB-D yaw, `[z]` zero odometry/IMU reference, `[r]` reload vehicle profile, `[s]` save report, `[q]` quit. The header also flags any mismatch between live `/tf_static` and the disk profile.

- **Confirm active static TF** before starting Stage 1:

  ```bash
  ros2 run tf2_ros tf2_echo base_link base_footprint
  ros2 run tf2_ros tf2_echo base_link front_lidar_link
  ros2 run tf2_ros tf2_echo base_link front_camera_link
  ```

## Camera Pitch Mounting Guideline

For ground vehicles combining a 2D LiDAR (~40 cm above floor) with a short-range structured-light RGB-D camera such as the Orbbec Astra S (effective depth 0.45–2.2 m, vertical FOV 49.5 deg, mounted ~30 cm above floor), mechanically lock the camera bracket to **0 deg to +5 deg nose-down** (REP 103 convention: positive pitch tilts nose down):

| Camera Pitch | Floor Visible From | Lower Ray at 0.45 m | Upper Ray at 2.0 m | Recommendation |
|---|---|---|---|---|
| `0 deg` (level) | 0.65 m | 9.3 cm above floor | 1.22 m | Good balance |
| `+3 deg` to `+5 deg` | 0.53–0.57 m | 4.3–6.4 cm above floor | 1.02–1.10 m | **Recommended** — shrinks near blind spot while covering 75 cm table overhangs and the 0.90 m `voxel_layer` cap |
| `+8 deg` | 0.47 m | 1.1 cm above floor | 0.90 m | Upper practical limit |
| `>= +15 deg` (steep downward) | < 0.40 m (inside depth blind zone) | Below floor | <= 0.64 m | Avoid — misses table overhangs, loses LiDAR vertical overlap, and Nav2 `voxel_layer` does not mark negative drop-offs as obstacles |
| `<= -5 deg` (tilted upward) | >= 0.84 m | >= 13.9 cm | >= 1.44 m | Avoid — creates a low-obstacle blind zone and reduces floor inliers for calibration |

---

## Six-Stage Verification Procedure

### Stage 1: Floor Alignment (`base_height`, Camera `Z` / `Roll` / `Pitch`)

1. Park the vehicle stationary on a flat floor with **0.6–2.0 m of unobstructed floor** directly ahead. (The floor RANSAC fit evaluates points in the `0.4–2.2 m` depth window, so walls beyond `2.2 m` do not dilute floor inliers, but clutter inside `0.6–2.0 m` must be cleared.)
2. Watch **Panel 1 (RGB-D Floor & Pitch)** in `vk_verify`:
   - Adjust the camera bracket if needed until **Solved Pitch** is in the green `0..+5 deg` zone, **Inliers >= 30%**, and **RMS < 15 mm**.
   - Check **Solved Cam Z** against your tape measurement (`~0.039 m` above top deck / `~282 mm` above floor on `wheeltec-4wd-diff`): if they agree within `<= 10 mm` and you trust your measured `base_height` and `z`, you may uncheck *Update camera Z from floor fit* to preserve the measured `z`; otherwise keep it checked (or re-verify `base_height`) before clicking **Commit Tilt / Height**.
   - Restart `navigation.launch.py` ([Calibration practical notes](calibration.md#practical-bring-up-notes)) so `/tf_static` publishes the committed pose. Then verify in Panel 1 (`Cur Floor Z` and `Near / Far Z`) and RViz2 (`Fixed Frame = base_footprint`) that the floor cloud sits flush on `z = 0` and `local_costmap` shows zero false floor obstacles.
3. **Pass criteria**: Current floor median `|z| <= 10 mm` (target `<= 5 mm`), `inliers >= 30%`, `RMS < 15 mm`, zero false obstacles on clear floor.
4. **Diagnosis**:
   - Uniform vertical offset -> `front_camera.z` or `footprint.base_height` offset.
   - Near floor flush, far floor rising or sinking -> `front_camera.pitch` error (`1 deg` = `35 mm` at `2.0 m`).
   - Left/right floor height tilt -> `front_camera.roll` error.

> [!NOTE]
> **Prerequisite for Stage 2**: Stage 2A and 2B treat the 2D LiDAR as the horizontal reference frame. If the LiDAR was newly mounted or remounted, run the 3-step **LiDAR Orientation** capture in **Panel 3** (or `vk_calibrate --step lidar_orientation`) and restart `navigation.launch.py` before starting Stage 2.

### Stage 2A: Front-Plane Range (`front_lidar.x`, `front_camera.x`)

1. Place the tall flat cardboard box perpendicular to the vehicle centerline at **`X_true = 1.00 m`** and then **`1.50 m`** from the `base_link` driven-axle origin `x = 0`.
   - On `wheeltec-4wd-diff`, measuring from the front edge of the top deck (`x = +0.070 m`): `X_true = tape_from_deck_front + 0.070 m` (place the box **`0.930 m`** in front of the deck edge for `1.00 m`, and **`1.430 m`** for `1.50 m`).
2. Read **LiDAR Front X**, **Cam Front X**, and **Front dX** in **Panel 2**.
3. **Pass criteria**: `|X_lidar - X_true| <= 15 mm`, `|X_cam - X_true| <= 15 mm`, and `|dX| <= 15 mm`.
4. **Diagnosis**: A constant bias across both `1.00 m` and `1.50 m` indicates a translation error in `front_lidar.pose.xyz[0]` or `front_camera.pose.xyz[0]`.

### Stage 2B: Dual-Distance Target Alignment (`front_camera.y`, `front_camera.yaw`)

1. Place the narrow vertical target (`8–12 cm` wide, `> 45 cm` tall) inside the front **`+/-0.45 m` search corridor** and at least **`0.30 m` closer than any background wall or clutter** so both LiDAR and RGB-D lock onto the same foreground cluster (confirm both red and cyan target crosshairs sit on the target in **Panel 2**). Measure at **`1.0 m` (near)**, record **Target dY** (`y_cam - y_lidar`), then move the target to **`1.8 m` (far)** and record **Target dY** again.
2. **Decoupled diagnosis**:
   - **Constant `dY` at both 1.0 m and 1.8 m** -> lateral translation error in `front_camera.pose.xyz[1]` (for example, verifying the Orbbec Astra S IR lens lateral offset and sign).
   - **`dY` grows linearly with distance** -> camera yaw error (`delta_yaw ≈ atan((dY_far - dY_near) / 0.8 m)`). Face a room corner or structured walls at 0.8–2.0 m and click **Commit RGB-D Yaw** when `Yaw Conf >= 25%`, then restart `navigation.launch.py`.
3. **Pass criteria**: `|dY| <= 15 mm` across `1.0–1.8 m`, and `Yaw Conf >= 25%`.

### Stage 3: Four-Edge Footprint Boundary (`footprint.polygon`)

1. Keep the vehicle stationary and hold the tall cardboard box **vertically flush against each physical extreme** in turn, standing outside the box so your legs and hands stay clear of the other three measurement corridors:
   - Front: camera housing front face
   - Rear: trailing edge of the rear wheels
   - Left and Right: outer sidewalls of the tires
2. Read **Footprint F / R** and **Footprint L / R** clearances in **Panel 2** (and confirm visually in RViz2 against `/local_costmap/published_footprint`).
3. **Pass criteria**: When touching the physical chassis, LiDAR points sit **`10–20 mm` inside** the yellow footprint (`-10` to `-20 mm` clearance reading, highlighted green in Panel 2, reflecting the zero-padding safety margin in `local_costmap`). No physical edge may protrude outside the yellow box (`> 0 mm` red warning when touching).

### Stage 4: Straight-Line Local Odometry (`WHL_RADIUS`)

1. Mark a start line and a **`2.00 m`** (or `3.00 m`) end line on flat floor with masking tape.
2. Align the driven axle to the start line and click **Zero Reference** in **Panel 3**.
3. Drive straight at low speed (`0.2–0.3 m/s`) with pure linear velocity and zero steering input to the end mark (watch **Lateral Drift** in Panel 3; if drift exceeds `50–80 mm` over `2.0 m`, equalize tire pressure first). Measure the true traveled distance with the tape, enter it in **Tape distance (m)**, and click **Eval WHL_RADIUS**. Repeat twice in opposite directions and average.
4. **Pass criteria**: `|error_pct| <= 1.0%` (`<= 20 mm` over `2.0 m`).
5. **Adjustment**: If out of tolerance, update MCU `WHL_RADIUS` to the suggested value (`R_new = R_old * L_true / L_odom`), wait for Flash persistence (`unsaved == 0`), and **reboot the MCU**:

   ```bash
   ros2 param set /bridge WHL_RADIUS <suggested_radius_m>
   ```

   If the vehicle curves consistently to one side with zero yaw command, equalize left/right pneumatic tire pressure before adjusting `WHL_RADIUS`.

### Stage 5: In-Place 360 deg x 3 Spin (IMU Heading, LiDAR `x`, IMU Lever Arm)

> [!IMPORTANT]
> **Indoor ground prerequisite**: Confirm MCU `EKF_MAG_TYPE = 0` (`AUTO`, which resolves to `OFF` on ground vehicles) before spinning indoors (`ros2 param get /bridge EKF_MAG_TYPE`). Leaving magnetometer heading fusion enabled (`EKF_MAG_TYPE = 2`) with an uncalibrated compass near indoor steel or motor current distorts `odom` yaw by 15–25 deg mid-turn and smears straight walls into an X-shaped fan. Changing `EKF_MAG_TYPE` requires an MCU reboot.

1. Mark a heading reference line on the floor in a room with clear surrounding walls. Click **Zero Reference** in **Panel 3**.
2. **LiDAR `x` offset check (2x amplification)**: In RViz2, set `Fixed Frame = odom` and LaserScan `Decay Time = 25–30 s` (a full `360 deg` turn at `0.3 rad/s` takes ~21 s), then spin slowly (`0.3–0.4 rad/s`) through `180 deg` and `360 deg`.
   - Any LiDAR longitudinal error `delta_x` splits opposite walls by **`2 * delta_x`** at `180 deg`.
   - **Pass criteria**: Wall overlap thickness `<= 20–30 mm` (`|delta_x| <= 10–15 mm`).
3. **IMU heading scale check**: Spin slowly **+3 full turns (`+1080 deg`)** back to the floor tape line, read **Unwrapped Yaw** (tracked from `/odom` gyro-fused heading), click **Zero Reference**, and repeat **-3 full turns (`-1080 deg`)**.
   - **Pass criteria**: Heading error `<= 1.5 deg` per turn (`<= 4.5 deg` over 3 turns). If drifting, re-run L1 `gyro_bias`.
4. **IMU lever-arm dynamic tilt check**: Spin steadily at `0.9–1.0 rad/s` for 5–10 s and read **IMU Pitch / Max**, **IMU Roll / Max**, and **Accel X**.
   - **Pass criteria**: Peak dynamic pitch/roll drift `<= 2.0 deg` and prompt recovery to level upon stopping. (On `wheeltec-4wd-diff`, the onboard IMU sits `0.32 m` behind the driven axle, producing an expected centripetal `accel_x ≈ +0.32 m/s^2` at `1.0 rad/s`.)

### Stage 6: Closed-Loop Mapping and Low-Obstacle Check

1. Drive one closed loop around a room or corridor of known dimensions using `slam_toolbox` (`mode = "mapping"`).
   - Measure parallel wall spacing in RViz2 with the `Measure` tool and compare against the tape measure: target error **`<= 2–3 cm` (or `<= 1%`)**, with clean `90 deg` corners and no double walls.
   - If straight walls bend or the closure shows a double wall, run the 3-step **LiDAR Orientation** capture in **Panel 3** (or `vk_calibrate --step lidar_orientation`) and verify Stage 4 `WHL_RADIUS`.
2. Place the **20–25 cm tall, >= 15 cm wide low obstacle box** `1.5 m` ahead and drive slowly toward `0.5 m`:
   - Confirm `local_costmap` marks the box reliably inside `0.5–1.8 m` with no floor noise, and clears it within 1–2 s after removal when a valid floor or wall surface sits behind it within `raytrace_max_range` (`3.5 m`).
   - Note: In a long open corridor where depth pixels above the floor horizon exceed the structured-light range and return `NaN`, `VoxelLayer` cannot raytrace `NaN` rays — a few upper voxels may linger until a background surface enters depth range or the vehicle drives through.

---

## Acceptance Summary Table

| Stage | Target Parameters | Pass Threshold | Primary Action on Failure |
|---|---|---|---|
| **1. Floor plane** | `base_height`, camera `z / roll / pitch` | `\|z\| <= 10 mm`, inliers `>= 30%`, RMS `< 15 mm`, zero false floor obstacles | **Commit Tilt / Height** (`rgbd_tilt_height`) and restart navigation |
| **2A. Front plane** | `front_lidar.x`, `front_camera.x` | `\|X - X_true\| <= 15 mm`, `\|dX\| <= 15 mm` | Adjust `pose.xyz[0]` in user vehicle profile |
| **2B. Dual-distance pole** | `front_camera.y`, `front_camera.yaw` | `\|dY\| <= 15 mm` at 1.0 m and 1.8 m | Constant `dY` -> adjust `pose.xyz[1]`; growing `dY` -> **Commit RGB-D Yaw** |
| **3. Four-edge footprint** | `footprint.polygon` | `-20 mm <= clearance <= -10 mm` when flush against chassis | Adjust corresponding edge in `footprint.polygon` |
| **4. Straight line (2–3 m)** | MCU `WHL_RADIUS` | `\|error\| <= 1.0%` | Update `WHL_RADIUS`, save Flash, reboot MCU; equalize tire pressure |
| **5. 360 deg x 3 spin** | IMU heading, LiDAR `x`, IMU lever arm | Heading `<= 1.5 deg/turn`, wall thickness `<= 30 mm`, tilt drift `<= 2.0 deg` | Re-run `gyro_bias`, refine `front_lidar.x` |
| **6. Closed loop & low box** | End-to-end SLAM & `voxel_layer` | Map dimensions `<= 3 cm`, 20 cm box marks and clears cleanly | Re-run `lidar_orientation` (`Panel 3` or `vk_calibrate`) |

## Archiving Experimental Reports

While progressing through Stages 1–5 in the Web UI, click the per-stage **Pin** buttons (**Pin Floor (1)**, **Pin Front (2A)**, **Pin Pole (2B)**, **Pin F / R / L / Rgt**, **Pin Line (4)**, **Pin Spin (5)**) to capture each stage's smoothed measurement before moving the box or target (the header shows the pinned count and a **Clear Pins** button).

Click **Save Report** in the Web UI (or press `[s]` in CLI mode) at the end of a run to write paired timestamped reports under `~/.local/share/vehkernel/reports/`:

- `<vehicle>-<UTC-timestamp>.md` — human-readable summary table recording the active pose source (`live_tf` vs `profile`, plus any `/tf_static` mismatch), live snapshot checks, and all pinned stage measurements ready to paste into a pull request or Hardware Check ticket.
- `<vehicle>-<UTC-timestamp>.toml` — machine-readable snapshot of the evaluated poses, pose source, residuals, footprint clearances, odometry metrics, wheel-radius evaluation, and `[pinned.*]` stage entries.

> [!NOTE]
> `robot_state_publisher` loads sensor poses from the vehicle profile once at startup. Whenever you commit a pose update from `vk_verify` or `vk_calibrate`, restart `navigation.launch.py` ([Navigation](navigation.md)) before running the next verification check.
