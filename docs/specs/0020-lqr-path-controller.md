# Spec 0020: Gain-scheduled LQR path controller with built-in alignment and escape-safe collision regulation

**Status**: done. Issue: [#244](https://github.com/chimu0510/VehKernel/issues/244); tickets #245 to #250, with the Seam D hardware benchmark completed in #250 (see [MCU inner-loop tuning](../operations/mcu-inner-loop-tuning.md) and [Nav2 controller comparison](../reports/controller-benchmark.md)).

Until this spec is done, this file and its issue carry the same spec; update both in the same edit.

## Problem Statement

Vehkernel's navigation stack currently provides two selectable Nav2 path controllers via `controller:=rpp|mppi` (spec 0018, ADR-0029), paired with polygon-aware `SmacPlannerHybrid` (Reeds-Shepp) and the MCU's low-level body-velocity control chain (spec 0009):

- **`RegulatedPurePursuitController` (RPP)** computes a single geometric lookahead curvature (`2 * y_l / L^2`). It has no explicit cross-track error damping or curvature feedforward, tends to lag or cut tight turns, and couples obstacle avoidance directly into binary lookahead collision stops.
- **`MPPIController`** jointly optimizes path tracking, heading alignment, and polygon collision avoidance over 600 sampled trajectories. While capable in narrow corridors, coupling error feedback with stochastic obstacle scoring makes the closed-loop plant hard to analyze with classical control tools (transfer functions, pole placement, damping ratio, or step-response tuning), adds sampling variance, and uses substantially more CPU on the companion computer.
- **No deterministic, model-based feedback controller existed in the navigation stack.** Because the MCU already closes wheel speeds and gyroscope yaw rate cleanly (ADR-0013, spec 0009), the vehicle behaves as a well-characterized kinematic plant with bounded actuator lag. Separating global path generation, deterministic Frenet tracking, and directional safety checking enables systematic plant identification in SITL, predictable pole/gain tuning, and repeatable A/B comparison against RPP and MPPI.

## Solution

Deliver the twentieth milestone: a **deterministic, gain-scheduled discrete-time LQR path controller plugin (`vehkernel_lqr_controller`)** integrated into `vehkernel_bringup` as `controller:=lqr`, with **built-in direction-aware in-place heading alignment** and **directional `local_costmap` rollout + 4-stage escape-safe dynamic speed regulation** (`nav2_collision_monitor` stays disabled, matching `rpp` and `mppi`, so reverse escape motions and `EscapeObstacle` are never locked out at `t = 0`):

```text
Global Planner (SmacPlannerHybrid, REEDS_SHEPP, DistanceController 2.0 m)
  │  oriented, collision-free reference path P = {(x_k, y_k, theta_k)} in /plan frame (map)
  ▼
Primary Controller (vehkernel_lqr_controller::LqrController, 20 Hz)
  ├── PathSegmenter: Reeds-Shepp cusp splitting + micro-reversal absorption (< 0.08 m)
  ├── Built-in direction-aware in-place alignment (hysteresis enter/exit rad)
  ├── Pure C++20 Frenet LQR core: kinematic prediction -> DARE K(|v|) -> ff + fb
  └── Directional local_costmap rollout + 4-stage escape-safe dynamic speed regulation
  ▼
Velocity Smoother (20 Hz, single owner of vehicle acc_lim_x / acc_lim_theta)
  │  /cmd_vel (TwistStamped)
  ▼
MCU Control Chain (C50C firmware, spec 0009: gyro yaw-rate PI + wheel loops)
```

Afterwards:

- Operators select the LQR stack at launch with `controller:=lqr` (alongside `rpp` and `mppi`) without editing YAML or vehicle profile files.
- A pure-C++20 core library (`vehkernel_lqr_controller_core`) implements path cusp segmentation, Frenet error projection, curvature estimation, exact 2×2 discrete-time algebraic Riccati equation (DARE) solving, gain-scheduled feedback with reverse sign handling, kinematic pose prediction (`prediction_horizon_s`), braking-envelope curvature preview, and decoupled longitudinal speed profiling with zero ROS2 dependencies.
- Built-in direction-aware heading alignment handles startup, cusp, and goal-arrival rotation in place without `RotationShimController` (which previously ignored reverse path tangents).
- The ROS2 adapter performs directional `local_costmap` rollout (`FootprintCollisionChecker`) with 4-stage escape-safe dynamic speed regulation: probing ahead along the nominal arc, computing a braking-envelope speed cap applied inside `core_` before `slew_clamp_linear()`, holding with `w_target = 0.0` for `obstacle_stop_grace_s` (`1.2 s`) on transient blocks before throwing `NoValidControl`, and verifying the final emitted `(v_cmd, w_cmd)` while allowing escape motions when already grazing an obstacle.
- Diagnostic tracking telemetry (`/vehkernel/lqr_debug`) exposes $e_y$, $e_\theta$, $\kappa_{\text{ref}}$, feedforward vs. feedback $\omega_z$, and active segment state for SITL system identification and field tuning.

## User Stories

1. As a control engineer, I want a deterministic LQR path-tracking plugin (`controller:=lqr`) separated from obstacle-cost heuristics, so that I can model the vehicle plant, tune $Q$/$R$ weights predictably, and verify stability analytically and in SITL.
2. As a vehicle operator, I want built-in direction-aware in-place heading alignment whenever the startup or cusp angle error is large, so that the LQR controller never operates in its $v \to 0$ uncontrollable region or spins 180° on reverse starts.
3. As a vehicle operator, I want the LQR controller to follow Reeds-Shepp forward and reverse segments through cusps cleanly without diverging on reverse or spinning 180° at direction switches.
4. As a vehicle operator, I want directional `local_costmap` rollout and 4-stage escape-safe dynamic speed regulation to slow and halt the vehicle on live 2D LiDAR and depth obstacles, handing persistent blocks cleanly to `NavigateRecovery` (`EscapeObstacle` / replanning) without locking out reverse escape motions.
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
  - Diagonal state weights $Q = \mathrm{diag}(q_y, q_\theta)$ (`q_y > 0`, `q_theta > 0`) and scalar input weight $R = r_\omega > 0$ (exposed as Nav2 parameters `q_lateral`, `q_heading`, `r_angular`), plus optional spatial-domain reference speed `gain_schedule_ref_speed` ($v_{\text{ref}} \ge 0$, default `0.0` in core, `0.25 m/s` in `lqr.yaml`, preserving full cornering/cruise stiffness above `0.25 m/s` while tapering low-speed startup/creep gains).
  - When `gain_schedule_ref_speed > 0.0`, `GainTable::build()` uses $R_{\text{eff}}(|v|) = r_\omega \left(\frac{\max(|v|, v_{\text{ref}})}{|v|}\right)^2$, yielding spatial-domain speed invariance ($k_y(|v|) \propto |v|$, $k_\theta(|v|) \propto |v|$, constant spatial stiffness $k_y/|v|$ and damping ratio $\zeta$ for $|v| \le v_{\text{ref}}$, capping $R_{\text{eff}} = r_\omega$ for $|v| > v_{\text{ref}}$) and `GainTable::lookup()` linearly tapers gains to zero for $0 \le |v| < v_{\min,\text{lqr}}$.
  - At `configure()` (and on dynamic parameter update), solve the 2×2 DARE by fixed-tolerance Riccati iteration for a uniform speed grid $|v| \in [v_{\min,\text{lqr}}, v_{\max}]$ (e.g., 32 bins, zero heap allocation in the control loop, no Eigen dependency required).
  - At runtime, linearly interpolate $[k_y(|v|), k_\theta(|v|)]$ at the commanded speed magnitude $|v_{\text{cmd}}|$ (clamped below at $v_{\min,\text{lqr}}$ when `gain_schedule_ref_speed == 0.0`, or linearly tapered to zero when `gain_schedule_ref_speed > 0.0`).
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
- **Startup and path heading alignment (built-in)**:
  - `LqrControllerCore` handles startup, large-error, and cusp alignment directly using direction-aware hysteresis (`heading_align_enter_rad: 0.65`, `heading_align_exit_rad: 0.25`, `min_in_place_angular_vel: 0.25`) without `RotationShimController`, which previously ignored reverse path tangents.
- **Goal-arrival heading alignment**:
  - Once within `xy_goal_tolerance` (`0.25 m`), `LqrController` holds $v_{\text{cmd}} = 0$ and runs a bounded proportional heading-to-goal loop ($\omega = \mathrm{clamp}(-k_{\text{goal}}\, e_{\theta,\text{goal}}, -\omega_{\max}, \omega_{\max})$) until `SimpleGoalChecker` reports goal reached.

### 3. Decoupled longitudinal velocity profile

Longitudinal speed $v_{\text{cmd}}$ is computed deterministically from four independent bounds, keeping lateral LQR gains clean:

1. **Curvature bound**: $|v| \le \min\!\left(v_{\max,\text{dir}},\; \sqrt{a_{y,\max} / (|\kappa_{\text{ref}}| + \varepsilon)},\; \omega_{\max} / (|\kappa_{\text{ref}}| + \varepsilon)\right)$ so the vehicle never enters a tight turn faster than its angular-rate limit can track.
2. **Stop / cusp deceleration ramp**: $|v| \le \max\!\left(v_{\min,\text{approach}},\; \sqrt{2\, |a_{\text{decel}}|\, d_{\text{rem}}}\right)$ using remaining arc length to the active cusp or goal.
3. **Large-error linearization guard**: scale $|v|$ linearly down toward $v_{\min,\text{lqr}}$ when $|e_\theta| > \theta_{\text{slow}}$ (default `0.35 rad`) or $|e_y| > y_{\text{slow}}$ (default `0.20 m`) so the small-angle assumption holds while recovering from a disturbance.
4. **Slew-rate clamp**: enforce `acc_lim_x`, `decel_lim_x`, and `acc_lim_theta` from the Vehicle Profile.

### 4. Directional `local_costmap` safety & 4-stage dynamic speed regulation

- `nav2_collision_monitor` remains disabled for `controller:=lqr` (matching `rpp` and `mppi`) so reverse escape segments and `EscapeObstacle` are never locked out at `t = 0`.
- Instead, the ROS2 adapter (`LqrController`) performs directional `local_costmap` rollout (`FootprintCollisionChecker`) with 4-stage escape-safe dynamic speed regulation:
  1. **Grazing escape bypass**: When already in contact at `t = 0`, probes along `(v_cmd, w_cmd)` (`kEscapeProbeMinLinearM`, `kEscapeProbeMinAngularRad`) and permits commands that exit collision without re-entering.
  2. **Speed-aware forward arc probe (`obstacle_probe_horizon_s: 0.55`)**: Measures distance-to-collision `d_col` along the nominal trajectory over `d_probe = max(0.20, |v_actual| * obstacle_probe_horizon_s, d_stop_ref + 0.05)` and computes the exact quadratic braking speed cap $v_{\text{cap}} = \frac{2\, d_{\text{net}}}{t_{\text{lag}} + \sqrt{t_{\text{lag}}^2 + 2\, d_{\text{net}} / |a_{x,\min}|}}$ with $d_{\text{net}} = \max(0, d_{\text{col}} - d_{\text{cell}})$ (`braking_lag_time_s: 0.12`, `braking_cell_margin_m: 0.025`).
  3. **Core-level regulation & obstacle hold**: Applies the speed cap inside `core_` before `slew_clamp_linear()`, and when regulated below `min_regulated_linear_vel` (`0.05 m/s`), slews `v_target -> 0.0` (preserving turning curvature while `|v_cmd| > 0.05 m/s` and forcing `w_target = 0.0` once stopped) for up to `obstacle_stop_grace_s` (`1.2 s`) before throwing `nav2_core::NoValidControl` to trigger replanning or `EscapeObstacle`.
  4. **Post-regulation collision check (`collision_check_horizon_s: 0.50`, `dt: 0.05`)**: Verifies the actual emitted `(v_cmd, w_cmd)` against `local_costmap` to catch rear-overhang swings or sudden pop-in obstacles.

### 5. Package layout and bringup integration

- **New ROS2 package**: `bridge/vehkernel_lqr_controller/` (C++20, `ament_cmake`, `GPL-3.0-or-later`, mirroring `bridge/vehkernel_nav_behaviors/`):
  - `include/vehkernel_lqr_controller/lqr_core.hpp` and `src/lqr_core.cpp`: pure C++20 static library (`vehkernel_lqr_controller_core`) — DARE solver, gain table, path cusp segmenter, Frenet projector, curvature estimator, longitudinal profiler, and LQR control law. No `rclcpp` or Nav2 headers; compiled with `-Wall -Wextra -Wshadow -Werror` and optional `VK_CLANG_TIDY`.
  - `include/vehkernel_lqr_controller/lqr_controller.hpp` and `src/lqr_controller.cpp`: thin `nav2_core::Controller` plugin (`vehkernel_lqr_controller::LqrController`) exported via `controller_plugin.xml`.
  - `test/test_lqr_core.cpp`: GoogleTest unit suite covering math, gain scheduling, reverse stability, cusp segmentation, and kinematic closed-loop tracking.
- **Bringup preset & profile wiring** (`bridge/vehkernel_bringup/`):
  - Add `params/controllers/lqr.yaml` (`controller_frequency: 20.0`, `vehkernel_lqr_controller::LqrController`, and directional `local_costmap` speed-regulation defaults; `collision_monitor` stays disabled).
  - Extend `SUPPORTED_NAV2_CONTROLLERS` in `vehkernel_bringup/profile.py` to `{"rpp", "mppi", "lqr"}`; overlay `limits` into `LqrController` when `ctrl == "lqr"`.
  - Add `<exec_depend>vehkernel_lqr_controller</exec_depend>` to `bridge/vehkernel_bringup/package.xml`.
  - Update `docs/adr/0029-vehicle-profile-and-pluggable-navigation.md` with the selectable controller preset contract (`rpp`, `mppi`, `lqr`).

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
  - `generate_nav2_overlay(profile, controller="lqr")` maps vehicle limits into `LqrController` and keeps `local_costmap` `inflation_layer` disabled for polygon footprints.
  - `build_merged_nav2_params_file(profile, controller="lqr")` emits valid alias-free YAML with zero leftover RPP/MPPI keys.
- **Seam C: SITL + Bridge + Nav2 closed-loop integration (L3/L5, `vk-jazzy-nav2`).**
  - `controller_server` configures and activates cleanly with `controller:=lqr` on both `sitl` and `wheeltec-4wd-diff` profiles.
  - Closed-loop `NavigateToPose` in SITL reaches goals within `xy_goal_tolerance` with lateral tracking RMS $< 0.03\text{ m}$, zero oscillation at goal, and confirmed built-in in-place alignment on a 180° Reeds-Shepp turnaround.
  - Injected obstacle in `local_costmap` regulates speed smoothly and halts `/cmd_vel` before collision.
- **Seam D: hardware check on C50C V1.1 + Raspberry Pi 5 (L4, manual, `ready-for-human`).**
  - Side-by-side benchmark of `controller:=rpp`, `controller:=mppi`, and `controller:=lqr` on a real narrow-corridor course (e.g., 90 cm doorway round-trip): compare lateral RMS error, minimum physical LiDAR clearance, completion time, CPU usage, and directional `local_costmap` halt/yield + `EscapeObstacle` recovery on a placed obstacle.

## Out of Scope

- Replacing the MCU's low-level gyroscope yaw-rate PI or wheel-speed control loops (those remain on the MCU per ADR-0001 and spec 0009).
- Holonomic (`MECANUM_4`) or Ackermann (`ACKERMANN`) LQR models in Phase 1 (the core interface leaves room for frame-specific kinematics later, while Phase 1 targets `DIFF_2WD` / `SKID_4WD` differential frames).
- Online adaptive system identification or nonlinear trajectory optimization (MPC/MPPI already covers coupled obstacle-trajectory optimization under `controller:=mppi`).
- Dynamic in-flight hot-switching between `rpp`, `mppi`, and `lqr` via `/controller_selector` topic (selection remains a launch-time argument per ADR-0029).

## Further Notes

- **Comparison with `GracefulController`**: before finalizing the 2-state vs. 3-state LQR plant model, running a quick baseline with Nav2's built-in `GracefulController` can serve as an optional reference point for deterministic closed-loop tracking on the same hardware.
- **Why directional `local_costmap` rollout in the adapter instead of `nav2_collision_monitor`**: `nav2_collision_monitor` checks `t = 0.0` first and sits downstream of `behavior_server`, locking out even safe reverse LQR segments and `EscapeObstacle` after a grazing contact. Placing directional rollout and 4-stage speed regulation in the ROS2 adapter keeps `LqrControllerCore` pure and costmap-free while permitting escape motions that exit collision.
