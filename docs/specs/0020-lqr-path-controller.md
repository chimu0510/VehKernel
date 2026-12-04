# Spec 0020: Decoupled LQR path controller with Rotation Shim and independent safety filter

**Status**: in progress. Issue: [#244](https://github.com/chimu0510/VehKernel/issues/244); tickets #245 to #250, with the hardware check in #250.

Until this spec is done, this file and its issue carry the same spec; update both in the same edit.

## Problem Statement

Vehkernel's navigation stack currently provides two selectable Nav2 path controllers via `controller:=rpp|mppi` (spec 0018, ADR-0029), paired with polygon-aware `SmacPlannerHybrid` (Reeds-Shepp) and the MCU's low-level body-velocity control chain (spec 0009):

- **`RegulatedPurePursuitController` (RPP)** computes a single geometric lookahead curvature (`2 * y_l / L^2`). It has no explicit cross-track error damping or curvature feedforward, tends to lag or cut tight turns, and couples obstacle avoidance directly into binary lookahead collision stops.
- **`MPPIController`** jointly optimizes path tracking, heading alignment, and polygon collision avoidance over 600 sampled trajectories. While capable in narrow corridors, coupling error feedback with stochastic obstacle scoring makes the closed-loop plant hard to analyze with classical control tools (transfer functions, pole placement, damping ratio, or step-response tuning), adds sampling variance, and uses substantially more CPU on the companion computer.
- **No deterministic, model-based feedback controller exists in the navigation stack.** Because the MCU already closes wheel speeds and gyroscope yaw rate cleanly (ADR-0013, spec 0009), the vehicle behaves as a well-characterized kinematic plant with bounded actuator lag. Treating path generation, path-tracking feedback, and obstacle stopping as three decoupled layers enables systematic plant identification in SITL, predictable pole/gain tuning, and repeatable A/B comparison against RPP and MPPI.

## Solution

Deliver the twentieth milestone: a **deterministic, gain-scheduled discrete-time LQR path controller plugin (`vehkernel_lqr_controller`)** integrated into `vehkernel_bringup` as `controller:=lqr`, strictly decoupled from obstacle avoidance via **`nav2_rotation_shim_controller`** (handling $v \to 0$ alignment) and **`nav2_collision_monitor`** (handling real-time sensor-based safety stops):

```text
Global Planner (SmacPlannerHybrid, REEDS_SHEPP, DistanceController 2.0 m)
  │  oriented, collision-free reference path P = {(x_k, y_k, theta_k)}
  ▼
Controller Wrapper (nav2_rotation_shim_controller::RotationShimController)
  │  in-place heading alignment at v -> 0 (startup / large heading error)
  ▼
Primary Controller (vehkernel_lqr_controller::LqrController, 20 Hz)
  │  pure deterministic Frenet (e_y, e_theta) feedback + curvature feedforward
  │  Reeds-Shepp forward/reverse cusp segmentation + gain scheduling K(v)
  ▼
Velocity Smoother (20 Hz acceleration/deceleration limits)
  │  /cmd_vel_smoothed
  ▼
Independent Safety Filter (nav2_collision_monitor, 20 Hz, raw LiDAR + depth)
  │  polygon Slowdown / Stop filter; triggers BT progress recovery on block
  ▼
MCU Control Chain (C50C firmware, spec 0009: gyro yaw-rate PI + wheel loops)
```

Afterwards:

- Operators select the LQR stack at launch with `controller:=lqr` (alongside `rpp` and `mppi`) without editing YAML or vehicle profile files.
- A pure-C++20 core library (`vehkernel_lqr_controller_core`) implements path cusp segmentation, Frenet error projection, curvature estimation, exact 2×2 discrete-time algebraic Riccati equation (DARE) solving, gain-scheduled feedback with reverse sign handling, and decoupled longitudinal speed profiling with zero ROS2 dependencies.
- `RotationShimController` wraps `LqrController` for startup alignment where $v \to 0$ makes lateral error uncontrollable.
- `nav2_collision_monitor` runs as an independent safety filter downstream of `velocity_smoother`, using the vehicle profile's exact polygon footprint to slow down or stop before physical contact without polluting the LQR error law.
- Diagnostic tracking telemetry (`/vehkernel/lqr_debug`) exposes $e_y$, $e_\theta$, $\kappa_{\text{ref}}$, feedforward vs. feedback $\omega_z$, and active segment state for SITL system identification and field tuning.

## User Stories

1. As a control engineer, I want a deterministic LQR path-tracking plugin (`controller:=lqr`) separated from obstacle-cost heuristics, so that I can model the vehicle plant, tune $Q$/$R$ weights predictably, and verify stability analytically and in SITL.
2. As a vehicle operator, I want `RotationShimController` to align the vehicle heading in place whenever the startup angle error is large, so that the LQR controller never operates in its $v \to 0$ uncontrollable region.
3. As a vehicle operator, I want the LQR controller to follow Reeds-Shepp forward and reverse segments through cusps cleanly without diverging on reverse or spinning 180° at direction switches.
4. As a vehicle operator, I want an independent `nav2_collision_monitor` layer to slow and stop the vehicle on live 2D LiDAR and depth obstacles, handing blocked situations cleanly to `NavigateRecovery` (`EscapeObstacle` / replanning), so that decoupling safety from LQR never compromises physical safety.
5. As a control engineer, I want live tracking diagnostics ($e_y$, $e_\theta$, $\kappa_{\text{ref}}$, $v_{\text{cmd}}$, $\omega_{\text{ff}}$, $\omega_{\text{fb}}$) published during navigation, so that I can measure lateral RMS error, overshoot, and settling time in SITL and on hardware.
6. As a developer, I want the LQR math and path-segmentation core to live in a ROS2-free C++20 static library tested by GoogleTest, mirroring `vehkernel_nav_behaviors`, so that control-law invariants run fast in CI.

## Implementation Decisions

### 1. Plant model and discrete-time LQR formulation

- **Reference frame**: `base_link` sits on the differential-drive wheel axle centerline (the instantaneous center of rotation, ICR, where lateral body velocity $v_y \equiv 0$). Error states are evaluated at `base_link` in the active path segment's Frenet frame:
  - $e_y$: signed cross-track distance from `base_link` to the closest interpolated point on the active segment (positive to the left of the reference tangent).
  - $e_\theta = \mathrm{wrap}(\theta - \theta_{\text{ref}})$: signed heading error relative to the reference path orientation.
  - $\kappa_{\text{ref}}$: signed reference path curvature at the closest (or lightly previewed) path point, computed from smoothed three-point Menger curvature and clamped to $|\kappa_{\text{ref}}| \le 1 / R_{\min}$.
- **Linearized error dynamics** around longitudinal speed $v$ (valid for $|v| \ge v_{\min,\text{lqr}}$ and small $e_\theta$):
  $$\dot{e}_y = v\, e_\theta, \qquad \dot{e}_\theta = \omega - v\, \kappa_{\text{ref}}$$
  Discretized at controller period $T_s = 1 / f_{\text{ctrl}}$ (`0.05 s` at `20 Hz`):
  $$A(v) = \begin{bmatrix} 1 & v\, T_s \\ 0 & 1 \end{bmatrix}, \qquad B = \begin{bmatrix} 0 \\ T_s \end{bmatrix}$$
- **Cost function and DARE solver**:
  - Diagonal state weights $Q = \mathrm{diag}(q_y, q_\theta)$ (`q_y > 0`, `q_theta > 0`) and scalar input weight $R = r_\omega > 0$ (exposed as Nav2 parameters `q_lateral`, `q_heading`, `r_angular`).
  - At `configure()` (and on dynamic parameter update), solve the 2×2 DARE by fixed-tolerance Riccati iteration for a uniform speed grid $|v| \in [v_{\min,\text{lqr}}, v_{\max}]$ (e.g., 32 bins, zero heap allocation in the control loop, no Eigen dependency required).
  - At runtime, linearly interpolate $[k_y(|v|), k_\theta(|v|)]$ at the commanded speed magnitude $|v_{\text{cmd}}|$ (clamped below at $v_{\min,\text{lqr}}$).
- **Control law with curvature feedforward and reverse sign handling**:
  $$\omega_{\text{ff}} = v_{\text{cmd}}\, \kappa_{\text{ref}}$$
  $$\omega_{\text{fb}} = -\mathrm{sign}(v_{\text{cmd}})\, k_y(|v_{\text{cmd}}|)\, e_y - k_\theta(|v_{\text{cmd}}|)\, e_\theta$$
  $$\omega_{\text{cmd}} = \mathrm{clamp}(\omega_{\text{ff}} + \omega_{\text{fb}},\; -\omega_{\max},\; \omega_{\max})$$
  Flipping the sign of $k_y$ when $v_{\text{cmd}} < 0$ is mandatory because $\dot{e}_y = v\, e_\theta$ changes sign in reverse; without it, lateral feedback becomes positive feedback and diverges.
- **Optional actuator-lag compensation (Phase 2 extension)**: if SITL system identification shows MCU yaw-rate lag $\tau_\omega$ noticeably degrades phase margin at high gains, augment the discrete state to 3×3 $[e_y, e_\theta, \omega]^T$ with first-order lag $\omega_{k+1} = (1 - T_s/\tau_\omega)\omega_k + (T_s/\tau_\omega)u_k$ under the same core interface. Phase 1 starts with the 2-state model plus verified SITL delay characterization.

### 2. Handling `$v \to 0$`, startup alignment, and Reeds-Shepp cusps

- **Path direction segmentation**:
  - When `setPlan()` receives a global path from `SmacPlannerHybrid`, `PathSegmenter` splits it into contiguous monotonic segments (each tagged `Forward` or `Reverse`) wherever consecutive pose displacements reverse dot-product sign relative to pose heading.
  - Only the active segment is tracked at a time. As remaining arc length $d_{\text{seg}}$ to a cusp approaches `cusp_tolerance` (default `0.08 m`), the longitudinal profile decelerates cleanly to zero, advances to the next segment, and smoothly ramps into the new direction.
  - Because `SmacPlannerHybrid` already aligns segment headings at cusps, cusp transitions do not invoke an in-place 180° spin.
- **Startup alignment (`RotationShimController`)**:
  - Wrap `vehkernel_lqr_controller::LqrController` inside `nav2_rotation_shim_controller::RotationShimController` in `params/controllers/lqr.yaml`:
    - `angular_dist_threshold`: `0.45 rad` (~26°), `forward_sampling_distance`: `0.40 m`, `rotate_to_heading_angular_vel`: overlaid from `profile.limits.max_vel_theta`, `simulate_ahead_time`: `0.8 s`.
    - For reverse-first segments, `LqrController` reports the feasible heading or `RotationShimController` aligns to the segment's initial heading before handing off to LQR.
- **Goal-arrival heading alignment**:
  - Once within `xy_goal_tolerance` (`0.25 m`), `LqrController` holds $v_{\text{cmd}} = 0$ and runs a bounded proportional heading-to-goal loop ($\omega = \mathrm{clamp}(-k_{\text{goal}}\, e_{\theta,\text{goal}}, -\omega_{\max}, \omega_{\max})$) until `SimpleGoalChecker` reports goal reached.

### 3. Decoupled longitudinal velocity profile

Longitudinal speed $v_{\text{cmd}}$ is computed deterministically from four independent bounds, keeping lateral LQR gains clean:

1. **Curvature bound**: $|v| \le \min\!\left(v_{\max,\text{dir}},\; \sqrt{a_{y,\max} / (|\kappa_{\text{ref}}| + \varepsilon)},\; \omega_{\max} / (|\kappa_{\text{ref}}| + \varepsilon)\right)$ so the vehicle never enters a tight turn faster than its angular-rate limit can track.
2. **Stop / cusp deceleration ramp**: $|v| \le \max\!\left(v_{\min,\text{approach}},\; \sqrt{2\, |a_{\text{decel}}|\, d_{\text{rem}}}\right)$ using remaining arc length to the active cusp or goal.
3. **Large-error linearization guard**: scale $|v|$ linearly down toward $v_{\min,\text{lqr}}$ when $|e_\theta| > \theta_{\text{slow}}$ (default `0.35 rad`) or $|e_y| > y_{\text{slow}}$ (default `0.20 m`) so the small-angle assumption holds while recovering from a disturbance.
4. **Slew-rate clamp**: enforce `acc_lim_x`, `decel_lim_x`, and `acc_lim_theta` from the Vehicle Profile.

### 4. Independent safety filter (`nav2_collision_monitor`)

- `LqrController` performs **zero costmap queries** in its control law.
- When `controller:=lqr` is selected, `vehkernel_bringup` enables `nav2_collision_monitor` between `velocity_smoother` (`/cmd_vel_smoothed`) and the Bridge (`/cmd_vel`):
  - **`FootprintStop`** (`action_type: "stop"`): exact vehicle polygon expanded by a small configurable safety margin (default `0.02 m`), reading live 2D LiDAR (`scan`) and depth camera points (`points`, when present in the vehicle profile).
  - **`FootprintSlowdown`** (`action_type: "slowdown"`, `slowdown_ratio: 0.4`): forward-biased safety zone that smoothly reduces speed before entering the stop zone.
  - Because `collision_monitor` filters `/cmd_vel_smoothed -> /cmd_vel` at `20 Hz`, physical obstacles halt the vehicle immediately; if the obstacle persists beyond `SimpleProgressChecker`'s `movement_time_allowance`, `NavigateRecovery` runs `EscapeObstacle` / `BackUp` and triggers global replanning cleanly.
- For `controller:=rpp` and `controller:=mppi`, `collision_monitor` remains disabled by default so existing controller behavior is unchanged.

### 5. Package layout and bringup integration

- **New ROS2 package**: `bridge/vehkernel_lqr_controller/` (C++20, `ament_cmake`, `GPL-3.0-or-later`, mirroring `bridge/vehkernel_nav_behaviors/`):
  - `include/vehkernel_lqr_controller/lqr_core.hpp` and `src/lqr_core.cpp`: pure C++20 static library (`vehkernel_lqr_controller_core`) — DARE solver, gain table, path cusp segmenter, Frenet projector, curvature estimator, longitudinal profiler, and LQR control law. No `rclcpp` or Nav2 headers; compiled with `-Wall -Wextra -Wshadow -Werror` and optional `VK_CLANG_TIDY`.
  - `include/vehkernel_lqr_controller/lqr_controller.hpp` and `src/lqr_controller.cpp`: thin `nav2_core::Controller` plugin (`vehkernel_lqr_controller::LqrController`) exported via `controller_plugin.xml`.
  - `test/test_lqr_core.cpp`: GoogleTest unit suite covering math, gain scheduling, reverse stability, cusp segmentation, and kinematic closed-loop tracking.
- **Bringup preset & profile wiring** (`bridge/vehkernel_bringup/`):
  - Add `params/controllers/lqr.yaml` (`controller_frequency: 20.0`, `RotationShimController` wrapping `vehkernel_lqr_controller::LqrController`, and `collision_monitor` polygon config).
  - Extend `SUPPORTED_NAV2_CONTROLLERS` in `vehkernel_bringup/profile.py` to `{"rpp", "mppi", "lqr"}`; overlay `limits` into `RotationShimController` / `LqrController` and inject the vehicle polygon + observation sources into `collision_monitor` when `ctrl == "lqr"`.
  - Add `<exec_depend>nav2_rotation_shim_controller</exec_depend>` and `<exec_depend>vehkernel_lqr_controller</exec_depend>` to `bridge/vehkernel_bringup/package.xml`.
  - Update `docs/adr/0029-vehicle-profile-and-pluggable-navigation.md` with the selectable controller preset contract (`rpp`, `mppi`, `lqr`) and independent safety-filter layering.

### 6. Diagnostics and system identification

- `LqrController` publishes a lightweight diagnostic message on `/vehkernel/lqr_debug` (configurable via `publish_debug: true`) containing `e_y`, `e_theta`, `kappa_ref`, `v_cmd`, `w_ff`, `w_fb`, `w_cmd`, `segment_index`, and `segment_reverse`.
- Add a host/SITL helper script (`tools/nav/lqr_sysid.py` or under `bridge/vehkernel_lqr_controller/scripts/`) to command velocity and yaw-rate steps in SITL or on hardware, fit first-order actuator time constants $(\tau_v, \tau_\omega)$, and report closed-loop lateral RMS error, peak overshoot, and settling time from recorded bags or logs.

## Testing Decisions

- **Seam A: pure-C++20 LQR core (L1, GoogleTest, `vk-jazzy-nav2` / devcontainer, zero ROS2).**
  - DARE solver accuracy: verify discrete Riccati residual $< 10^{-9}$ and closed-loop eigenvalue spectral radius $\rho(A - B K) < 1$ across the full speed range $[v_{\min,\text{lqr}}, v_{\max}]$ and multiple $(q_y, q_\theta, r_\omega)$ sets.
  - Path segmentation & curvature: verify multi-cusp Reeds-Shepp paths split at exact reversal indices, and Menger curvature matches analytical circle radius $1/R$ within 2%.
  - Closed-loop kinematic simulation:
    - Straight-line lateral step ($e_y = 0.15\text{ m}$): monotonic convergence to $|e_y| < 0.01\text{ m}$ with bounded overshoot.
    - Constant-curvature arc ($R = 0.50\text{ m}$): steady-state $|e_y| < 0.01\text{ m}$ with curvature feedforward enabled (and verify degraded error when feedforward is zeroed).
    - Reverse segment ($v < 0$): lateral step ($e_y = 0.10\text{ m}$) converges stably, proving reverse sign-flip correctness.
    - Forward-to-reverse cusp maneuver: decelerates cleanly at cusp, switches segment, and reaches final pose.
- **Seam B: bringup preset & overlay tests (L1, pytest, zero ROS2).**
  - `generate_nav2_overlay(profile, controller="lqr")` maps vehicle limits into `LqrController` / `RotationShimController` and enables `collision_monitor` with the exact vehicle polygon and sensor topics.
  - `build_merged_nav2_params_file(profile, controller="lqr")` emits valid alias-free YAML with zero leftover RPP/MPPI keys.
- **Seam C: SITL + Bridge + Nav2 closed-loop integration (L3/L5, `vk-jazzy-nav2`).**
  - `controller_server` configures and activates cleanly with `controller:=lqr` on both `sitl` and `wheeltec-4wd-diff` profiles.
  - Closed-loop `NavigateToPose` in SITL reaches goals within `xy_goal_tolerance` with lateral tracking RMS $< 0.03\text{ m}$, zero oscillation at goal, and confirmed `RotationShimController` engagement on a 120° rear-facing goal.
  - Injected obstacle in `collision_monitor` halts `/cmd_vel` to zero within 2 control cycles (`<= 100 ms`).
- **Seam D: hardware check on C50C V1.1 + Raspberry Pi 5 (L4, manual, `ready-for-human`).**
  - Side-by-side benchmark of `controller:=rpp`, `controller:=mppi`, and `controller:=lqr` on a real narrow-corridor course (e.g., 90 cm doorway round-trip): compare lateral RMS error, minimum physical LiDAR clearance, completion time, CPU usage, and `collision_monitor` stop + `EscapeObstacle` recovery on a placed obstacle.

## Out of Scope

- Replacing the MCU's low-level gyroscope yaw-rate PI or wheel-speed control loops (those remain on the MCU per ADR-0001 and spec 0009).
- Holonomic (`MECANUM_4`) or Ackermann (`ACKERMANN`) LQR models in Phase 1 (the core interface leaves room for frame-specific kinematics later, while Phase 1 targets `DIFF_2WD` / `SKID_4WD` differential frames).
- Online adaptive system identification or nonlinear trajectory optimization (MPC/MPPI already covers coupled obstacle-trajectory optimization under `controller:=mppi`).
- Dynamic in-flight hot-switching between `rpp`, `mppi`, and `lqr` via `/controller_selector` topic (selection remains a launch-time argument per ADR-0029).

## Further Notes

- **Dependency check**: `ros-jazzy-nav2-rotation-shim-controller` and `ros-jazzy-nav2-collision-monitor` are part of the standard `nav2_bringup` package set on ROS2 Jazzy; verify installation on both `vk-jazzy-nav2` and the Raspberry Pi 5 before implementing the bringup ticket.
- **Comparison with `GracefulController`**: before finalizing the 2-state vs. 3-state LQR plant model, running a quick baseline with Nav2's built-in `GracefulController` can serve as an optional reference point for deterministic closed-loop tracking on the same hardware.
- **Why `collision_monitor` instead of costmap checks inside LQR**: keeping `LqrController` free of costmap coupling guarantees that any tuning change to $Q$, $R$, or speed profile affects only tracking dynamics, while safety margins are audited and tuned independently in `collision_monitor`.
