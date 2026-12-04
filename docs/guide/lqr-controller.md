# LQR path controller design and tuning guide

Vehkernel includes a deterministic, gain-scheduled discrete-time **Linear Quadratic Regulator (LQR)** path-tracking controller (`vehkernel_lqr_controller::LqrController`), selectable at launch via `controller:=lqr` ([Spec 0020](../specs/0020-lqr-path-controller.md), [ADR-0029](../adr/0029-vehicle-profile-and-pluggable-navigation.md)).

This guide documents the controller's control-theoretic formulation, every configurable parameter, the complete hardware field-tuning progression (v0 → v5) on the Wheeltec 4WD-Diff C50C testbed, a step-by-step tuning procedure for new vehicles, and an engineering roadmap for future high-speed and high-precision upgrades. For the MCU inner-loop latency tuning that enabled v5 and the apples-to-apples A/B/C hardware benchmark against `rpp` and `mppi`, see [MCU inner-loop tuning](mcu-inner-loop-tuning.md) and [Nav2 controller comparison](controller-comparison.md).

```bash
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=wheeltec-4wd-diff \
  localization:=rtabmap \
  mode:=localization \
  map:=office \
  controller:=lqr
```

> **Isolation guarantee**: All LQR code and parameters live exclusively in `bridge/vehkernel_lqr_controller/`, `bridge/vehkernel_bringup/params/controllers/lqr.yaml`, and the `ctrl == "lqr"` branch of `profile.py`. Selecting `controller:=rpp` or `controller:=mppi` is completely unaffected.

---

## 1. Architecture overview

Because the C50C MCU already closes wheel speeds and gyroscope yaw rate in hardware ([ADR-0013](../adr/0013-control-chain-and-vehicle-models.md), [Spec 0009](../specs/0009-body-velocity-control.md)), the robot behaves from the companion computer's perspective as a well-characterized differential-drive kinematic plant with a measurable first-order actuator lag. `LqrController` exploits this structure by separating global path generation, deterministic Frenet-frame tracking, and directional safety checking into clean layers:

```text
Global Planner (SmacPlannerHybrid, REEDS_SHEPP, DistanceController 2.0 m)
  │  oriented, collision-free reference path P = {(x_k, y_k, theta_k)} in /plan frame (map)
  ▼
LqrController (20 Hz, tracks directly in /plan frame)
  ├── PathSegmenter: splits Reeds-Shepp cusps, drops micro-reversal jitter (< 0.08 m),
  │     computes smoothed wide-chord tangents & clamped 3-point Menger curvature
  ├── Built-in direction-aware in-place alignment (startup, large heading error, goal arrival)
  ├── Pure C++20 Frenet LQR core (vehkernel_lqr_controller_core, zero heap allocs/tick):
  │     kinematic pose prediction -> Frenet (e_y, e_theta) -> 2x2 DARE gain lookup K(|v|)
  │     -> curvature feedforward + feedback + braking-envelope preview & lag guards
  └── Directional local_costmap rollout + 4-stage dynamic speed regulation (FootprintCollisionChecker):
        graduated braking/yield before obstacles, escape-safe exit when grazing, NoValidControl after grace
  ▼
Nav2 velocity_smoother (20 Hz, single owner of vehicle acc_lim_x / acc_lim_theta)
  │  /cmd_vel (TwistStamped)
  ▼
ROS2 Bridge -> C50C MCU Control Chain (gyro yaw-rate PI + wheel velocity loops)
```

### Comparison with RPP and MPPI

| Property | `controller:=rpp` (Regulated Pure Pursuit) | `controller:=mppi` (Model Predictive Path Integral) | `controller:=lqr` (`LqrController`) |
|---|---|---|---|
| **Control principle** | Geometric lookahead arc ($\kappa = 2 y_l / L^2$) | Stochastic sampling over 600 trajectories | Gain-scheduled discrete-time LQR + curvature feedforward |
| **Determinism & analyzability** | Deterministic, heuristic lookahead | Stochastic (sampling variance), coupled cost terms | Fully deterministic; analyzable with poles, damping, and FOPDT lag |
| **Tight corners & S-curves** | Tends to cut corners or lag on curvature transitions | Strong in clutter; relies on cost-weight balance | Tracks curvature explicitly via $v \kappa_{\text{ref}}$ + pre-corner preview |
| **Reeds-Shepp reverse & cusps** | Basic reverse support | Native sampling | Explicit cusp segmentation, reverse sign-flip, and smooth stop-and-handoff |
| **Obstacle handling** | Binary lookahead collision check | Coupled trajectory cost repulsion | Directional forward-rollout check in `local_costmap` (escape-safe) |
| **Companion CPU load** | Very low | High (600 rollouts × horizon per tick) | Very low ($O(1)$ gain table lookup, zero allocations per tick) |
| **Best use case** | Simple open-space baseline | Dense dynamic clutter needing local path deformation | Precision tracking, repeatable benchmarking, control-system tuning |

---

## 2. Control-theoretic design

### 2.1 Frenet-frame error model and gain-scheduled DARE

The vehicle's `base_link` sits on the driven wheel axle centerline (the instantaneous center of rotation, where lateral body velocity $v_y \equiv 0$). Projecting `base_link` onto the active monotonic path segment yields two Frenet error states:

- **$e_y$ (m)**: signed cross-track distance from `base_link` to the closest interpolated point on the reference path (positive to the left of the reference tangent).
- **$e_\theta = \mathrm{wrap}(\theta - \theta_{\text{ref}})$ (rad)**: signed heading error relative to the segment tangent (shifted by $\pi$ on reverse segments so $e_\theta = 0$ means the rear of the vehicle points along the reverse travel direction).

Linearizing around longitudinal speed $v$ (valid for $|v| \ge v_{\min,\text{lqr}}$ and small $e_\theta$) gives the kinematic error dynamics:

$$\dot{e}_y = v\, e_\theta, \qquad \dot{e}_\theta = \omega - v\, \kappa_{\text{ref}}$$

Discretizing with controller period $T_s = 1 / f_{\text{ctrl}}$ (`0.05 s` at `20 Hz`) yields the linear discrete-time plant:

$$A(v) = \begin{bmatrix} 1 & v\, T_s \\ 0 & 1 \end{bmatrix}, \qquad B = \begin{bmatrix} 0 \\ T_s \end{bmatrix}$$

Minimizing the infinite-horizon quadratic cost

$$J = \sum_{k=0}^{\infty} \left( q_y\, e_{y,k}^2 + q_\theta\, e_{\theta,k}^2 + R_{\text{eff}}(|v|)\, \omega_{\text{fb},k}^2 \right)$$

produces the optimal feedback gain $K(|v|) = [k_y(|v|),\; k_\theta(|v|)]$ via the 2×2 discrete-time algebraic Riccati equation (DARE). When `gain_schedule_ref_speed` ($v_{\text{ref}} > 0$) is configured (`0.25 m/s` in `lqr.yaml`, preserving full cornering/cruise stiffness above `0.25 m/s` while tapering low-speed startup/creep gains), `GainTable` scales the steering-effort weight by

$$R_{\text{eff}}(|v|) = r_\omega \left(\frac{\max(|v|,\, v_{\text{ref}})}{|v|}\right)^2$$

and linearly tapers $[k_y, k_\theta]$ from `v_min_lqr` down to zero for $|v| < v_{\min,\text{lqr}}$. For $|v| \le v_{\text{ref}}$, this yields **spatial-domain speed invariance**: $k_y(|v|) \propto |v|$ and $k_\theta(|v|) \propto |v|$, keeping spatial stiffness $k_y / |v|$ and damping ratio $\zeta$ constant across speed so slowing down never tightens turning radius $R = v/\omega$ or amplifies low-speed steering jerk. For $|v| > v_{\text{ref}}$, $R_{\text{eff}} = r_\omega$ caps high-speed bandwidth cleanly (setting `gain_schedule_ref_speed: 0.0` restores classic constant-$R$ DARE). At `configure()` (and on dynamic parameter changes), `GainTable` solves the DARE across `gain_table_bins` uniform speeds in $[v_{\min,\text{lqr}}, \max(|v_{\max}|, |v_{\min}|)]$. At runtime, each 20 Hz tick performs an $O(1)$ linear interpolation with zero heap allocations.

The steering law combines **curvature feedforward** with **gain-scheduled feedback**:

$$\omega_{\text{ff}} = v_{\text{cmd}}\, \kappa_{\text{ref}}$$

$$\omega_{\text{fb}} = -\mathrm{sign}(v_{\text{cmd}})\, k_y(|v_{\text{cmd}}|)\, e_y - k_\theta(|v_{\text{cmd}}|)\, e_\theta$$

$$\omega_{\text{cmd}} = \mathrm{clamp}\!\left(\omega_{\text{ff}} + \omega_{\text{fb}},\; -\omega_{\max},\; \omega_{\max}\right)$$

> **Why `sign(v_cmd)` is essential in reverse**: When backing up ($v < 0$), $\dot{e}_y = v\, e_\theta$ flips sign. Negating $k_y$ when $v_{\text{cmd}} < 0$ preserves negative feedback; omitting the sign flip turns lateral correction into positive feedback and immediately diverges on Reeds-Shepp reverse segments.

### 2.2 Decoupled longitudinal velocity profile

Keeping longitudinal speed $v_{\text{cmd}}$ decoupled from the angular Riccati law allows predictable pole placement while respecting physical chassis bounds. Each tick computes the target speed magnitude as the minimum of four constraints:

1. **Curvature bound with feedback headroom**:
   $$|v| \le \min\!\left(v_{\max,\text{dir}},\; \sqrt{\frac{a_{y,\max}}{|\kappa_{\text{preview}}| + \varepsilon}},\; \frac{\alpha_{\omega}\, \omega_{\max}}{|\kappa_{\text{preview}}| + \varepsilon}\right)$$
   where $\kappa_{\text{preview}}$ is the peak curvature across a forward preview window `max(curvature_preview_dist, |v_prev|)` meters ahead, and $\alpha_\omega =$ `curvature_wz_fraction` reserves $(1 - \alpha_\omega)\,\omega_{\max}$ of yaw-rate authority strictly for LQR feedback.
2. **Stop / cusp deceleration ramp**:
   $$|v| \le \max\!\left(v_{\min,\text{approach}},\; \sqrt{2\, |a_{x,\min}|\, d_{\text{rem}}}\right)$$
   decelerating smoothly into Reeds-Shepp cusps or the final goal.
3. **Large-error linearization guard**: linearly tapers $|v|$ toward `v_min_lqr` whenever $|e_\theta| > \theta_{\text{slow}}$ or $|e_y| > y_{\text{slow}}$ so the small-angle linearization remains valid during disturbance recovery.
4. **Yaw-rate tracking lag guard**: after computing raw steering $\omega_{\text{raw}}$, if measured yaw rate lags behind command by more than `yaw_rate_lag_threshold` ($|\omega_{\text{raw}} - \omega_{\text{odom}}| > \Delta\omega_{\text{lag}}$)—typically across an S-curve curvature sign flip—linear speed scales down toward `v_min_lqr` (decaying linearly over `0.65 rad/s`) until chassis yaw rate catches up, then recomputes $\omega_{\text{ff}}$ and $\omega_{\text{fb}}$.

### 2.3 Five practical mechanisms discovered during real-hardware bring-up

Pure textbook kinematic LQR works cleanly in an ideal zero-lag simulator, but real wheeled robots introduce actuator lag, static friction, SLAM frame updates, planner smoothing artifacts, and physical obstacles. Five architectural choices bridge that gap:

1. **Internal command slew-clamping (`last_cmd_`) instead of `/odom` slew-clamping**: Clamping the next command against measured `/odom` creates a fixed-point deadlock whenever tire stiction, actuator lag, or external scaling keeps measured speed below commanded speed. Clamping against the controller's own previous command `last_cmd_` (seeded from `/odom` only on the first tick after `reset()` or an idle gap `> 0.5 s`, and preserved across routine 2 m replans) eliminates stiction lockups completely.
2. **Kinematic pose prediction (`prediction_horizon_s`)**: Real ROS2 + MCU loops exhibit 250–400 ms of total phase lag (smoother + transport + inner velocity loop). Without delay compensation, high-gain LQR over-corrects stale errors and enters a sustained limit-cycle weave. Evaluating Frenet errors and curvature at `step_unicycle(current_pose, v_odom, w_odom, prediction_horizon_s)` provides phase lead that stabilizes tracking without lowering vehicle acceleration limits.
3. **Single-point angular slew enforcement (`enable_angular_slew_limit: false`)**: Nav2's `velocity_smoother` already enforces the vehicle's exact `acc_lim_theta` downstream. Running a second angular slew clamp inside `LqrController` stacks two cascaded rate limiters and adds unnecessary phase lag on tight turns.
4. **Built-in direction-aware heading alignment & micro-reversal absorption**: Nav2's stock `RotationShimController` computes target heading from forward displacement only (`atan2(dy, dx)`), causing bogus 180° spin attempts when a Reeds-Shepp path begins in reverse. Replacing it with hysteresis-based alignment (`heading_align_enter_rad` / `heading_align_exit_rad`) inside `LqrControllerCore` handles both forward and reverse segments natively, while `PathSegmenter` drops smoother-induced micro-reversals shorter than `min_reversal_segment_length` so chord tangents never spike by 180°.
5. **`/plan`-frame tracking & directional `local_costmap` collision checking**: Tracking directly in `/plan`'s native frame (`map`)—transforming only the robot's single pose per tick—prevents `map -> icp_odom` SLAM updates from detaching a frozen local path. Meanwhile, rolling out `(v_cmd, w_cmd)` directly against `local_costmap` in the ROS2 adapter blocks commands driving into obstacles while **allowing escape motions that clear a grazing obstacle**, avoiding the permanent `t = 0` lockout discovered with `nav2_collision_monitor` (see [Section 4](#4-field-tuning-case-study-wheeltec-4wd-diff-c50c)).

---

## 3. Parameter reference

All parameters are declared under `controller_server.ros__parameters.FollowPath.*` in [`bridge/vehkernel_bringup/params/controllers/lqr.yaml`](../../bridge/vehkernel_bringup/params/controllers/lqr.yaml). Parameters marked **Dynamic = Yes** can be tuned live with `ros2 param set /controller_server FollowPath.<param> <value>` without restarting navigation (changing LQR weights or speed limits automatically rebuilds the DARE gain table).

### 3.1 Vehicle kinematic limits (overlaid automatically by `profile.py`)

`vehkernel_bringup/profile.py` overwrites these six parameters from the active vehicle profile's `[limits]` section at launch time so controller bounds always match the physical chassis.

| Parameter | `lqr.yaml` default | Overlaid from profile | Units | Dynamic | Physical role |
|---|---|---|---|---|---|
| `vx_max` | `0.5` | `limits.max_vel_x` | m/s | Yes | Maximum forward linear speed. |
| `vx_min` | `-0.3` | `limits.min_vel_x` | m/s | Yes | Maximum reverse linear speed (negative). |
| `wz_max` | `1.5` | `limits.max_vel_theta` | rad/s | Yes | Maximum angular velocity magnitude (also sets feedforward + feedback saturation cap). |
| `ax_max` | `1.0` | `limits.acc_lim_x` | m/s² | Yes | Maximum forward linear acceleration for internal slew clamp. |
| `ax_min` | `-1.0` | `limits.decel_lim_x` | m/s² | Yes | Maximum deceleration (negative); also governs stop/cusp braking distance $\sqrt{2|a_{x,\min}|d_{\text{rem}}}$. |
| `az_max` | `2.0` | `limits.acc_lim_theta` | rad/s² | Yes | Internal angular slew limit (active only when `enable_angular_slew_limit: true`). |

### 3.2 LQR weights and gain table

The closed-loop poles depend only on the **ratios** $q_y / r_\omega$ and $q_\theta / r_\omega$. Keeping `r_angular = 1.0` as the reference unit makes `q_lateral` and `q_heading` intuitive to read and compare.

| Parameter | `lqr.yaml` default | Core default | Units | Dynamic | Physical meaning & tuning effect |
|---|---|---|---|---|---|
| `q_lateral` | `14.0` | `15.0` | 1/m² | Yes | Cross-track error weight $q_y$. Raising `q_lateral` pulls the vehicle back onto the centerline faster (increases natural frequency $\omega_n$), but excessive values induce weaving when actuator lag is present. Typical range: `6.0–20.0`. |
| `q_heading` | `5.0` | `3.0` | 1/rad² | Yes | Heading error weight $q_\theta$. Acts primarily as **damping** ($\zeta$) for the lateral loop because $\dot{e}_y = v\, e_\theta$. Raising `q_heading` relative to `q_lateral` damps oscillations and prevents S-curve overshoot. Typical range: `2.0–8.0`. |
| `r_angular` | `1.0` | `1.0` | s²/rad² | Yes | Steering effort weight $r_\omega$. Raising `r_angular` softens both $k_y$ and $k_\theta$ simultaneously, increasing phase margin at the cost of slower convergence. Keep at `1.0` and tune `q_lateral` / `q_heading`. |
| `gain_schedule_ref_speed` | `0.25` | `0.0` | m/s | Yes | Spatial-domain gain scheduling reference speed $v_{\text{ref}}$. When `> 0.0`, `GainTable` solves DARE with $R_{\text{eff}}(\|v\|) = r_\omega (\max(\|v\|, v_{\text{ref}}) / \|v\|)^2$ and linearly tapers gains to zero below `v_min_lqr`, preserving constant spatial stiffness $k_y / \|v\|$ and damping ratio $\zeta$ across speed. `0.25 m/s` preserves full cornering/cruise stiffness above `0.25 m/s` while tapering low-speed startup/creep gains; `0.0` disables scaling (classic constant-$R$ DARE). |
| `v_min_lqr` | `0.12` | `0.08` | m/s | Yes | Lower speed bound of the gain-scheduling table and speed floor for error/lag slowdowns. Prevents DARE gains from blowing up as $v \to 0$ and keeps the robot above tire static friction. |
| `gain_table_bins` | `32` | `32` | count | Yes | Number of uniform speed grid points in $[v_{\min,\text{lqr}}, v_{\max}]$ pre-solved at configure time (`>= 2`). `32` yields negligible interpolation error. |
| `enable_curvature_feedforward` | `true` | `true` | bool | Yes | Enables $\omega_{\text{ff}} = v_{\text{cmd}}\kappa_{\text{ref}}$. Keep `true` in production; set `false` only for controlled A/B benchmarking. |

### 3.3 Delay compensation, curve speed regulation, and lag guards

These parameters were the primary difference between weaving and crisp 1–6 cm tracking on real hardware.

| Parameter | `lqr.yaml` default | Core default | Units | Dynamic | Physical meaning & tuning effect |
|---|---|---|---|---|---|
| `prediction_horizon_s` | `0.15` | `0.0` | s | Yes | Kinematic look-ahead time used to predict `base_link` pose before computing Frenet errors and curvature. Compensates smoother + transport + MCU velocity-loop delay. Set near **60–80% of total closed-loop angular lag** (`0.15 s` for the tuned C50C inner loop; `0.20–0.30 s` on untuned `260 ms` firmware). Too high erodes gain margin or causes corner-cutting; `0.0` causes delayed-feedback weaving. |
| `max_lateral_accel` | `0.30` | `0.60` | m/s² | Yes | Centripetal acceleration cap $v \le \sqrt{a_{y,\max}/|\kappa|}$. Directly shapes cornering speed: at $R = 0.30\text{ m}$ ($\kappa = 3.33\text{ m}^{-1}$), `0.30` caps corner speed to `0.30 m/s` (vs. `0.42 m/s` at `0.60`). Lower values tighten corner tracking on heavy or high-lag chassis. |
| `curvature_wz_fraction` | `0.65` | `1.0` | ratio (0, 1] | Yes | Fraction of `wz_max` available to curvature feedforward when bounding curve speed. At `0.65` with `wz_max = 1.0`, feedforward is capped at `0.65 rad/s`, reserving **35% (`0.35 rad/s`) of steering headroom** strictly for LQR error correction inside tight turns. |
| `curvature_preview_dist` | `0.45` | `0.0` | m | Yes | Minimum forward arc length scanned for peak upcoming curvature when regulating speed (effective window uses `max(curvature_preview_dist, braking_envelope)` where `braking_envelope` scales with $v^2 / (2|a_{x,\min}|)$ plus actuator lag). Forces smooth deceleration *before* corner entry rather than braking inside the apex. |
| `enable_angular_slew_limit` | `false` | `true` | bool | Yes | Enables internal angular slew clamping using `az_max`. Keep `false` when Nav2 `velocity_smoother` is active (default in Vehkernel) to avoid double slew-limiting phase lag; set `true` in standalone core tests without a downstream smoother. |
| `yaw_rate_lag_threshold` | `0.35` | `0.35` | rad/s | Yes | Triggers temporary speed reduction toward `v_min_lqr` whenever $|\omega_{\text{raw}} - \omega_{\text{odom}}|$ exceeds this threshold (full taper over an additional `0.65 rad/s`). Prevents wide lateral drift across S-curve inflections when yaw rate is still reversing sign. Set `0.0` to disable. |
| `slowdown_heading_error` | `0.55` | `0.35` | rad | Yes | Heading error threshold (~31.5°) above which linear speed linearly tapers toward `v_min_lqr` to protect the small-angle linearization. |
| `slowdown_lateral_error` | `0.30` | `0.20` | m | Yes | Lateral error threshold above which linear speed linearly tapers toward `v_min_lqr`. |

### 3.4 Path geometry, cusps, and heading alignment

| Parameter | `lqr.yaml` default | Core default | Units | Dynamic | Physical meaning & tuning effect |
|---|---|---|---|---|---|
| `min_turning_radius` | `0.30` | `0.30` | m | Yes | Clamps estimated curvature to $|\kappa_{\text{ref}}| \le 1 / R_{\min}$. Match to `SmacPlannerHybrid.minimum_turning_radius` (`0.30 m` in `nav2_base.yaml`). |
| `curvature_window` | `5` | `3` | points | Yes | Half-window (in waypoints) for 3-point Menger curvature smoothing; also sets symmetric tangent chord half-stride `max(1, curvature_window / 2)`. Larger values (`5`) reject 5 cm grid quantization noise from `SmacPlannerHybrid`; overly large values blunt sharp turns. |
| `min_reversal_segment_length` | `0.08` | `0.08` | m | Yes | Absorbs spurious direction flips shorter than this length caused by global path smoothing and drops the opposite-direction jitter waypoints so tangents remain monotonic. |
| `cusp_tolerance` | `0.08` | `0.08` | m | Yes | Remaining arc length before a Reeds-Shepp cusp at which the controller commands a clean stop to zero before advancing to the next segment. |
| `min_approach_linear_velocity` | `0.10` | `0.05` | m/s | Yes | Minimum speed during final cusp/goal deceleration ramp and gentle overshoot pull-back. Must be high enough to overcome tire stiction (`0.10 m/s` on 4WD pneumatic tires). |
| `goal_heading_kp` | `2.0` | `1.8` | 1/s | Yes | Proportional gain used during both startup/cusp path heading alignment and final goal-arrival in-place rotation. |
| `heading_align_enter_rad` | `0.65` | `0.65` | rad | Yes | Hysteresis entry threshold (~37°) to pause linear motion and align in place with the active segment's forward or reverse tangent. Must be strictly greater than `heading_align_exit_rad`. |
| `heading_align_exit_rad` | `0.25` | `0.25` | rad | Yes | Hysteresis exit threshold (~14°) to hand back control to coupled LQR tracking. |
| `min_in_place_angular_vel` | `0.25` | `0.25` | rad/s | Yes | Minimum angular rate floor during in-place alignment (tapered smoothly inside the `0.02–0.05 rad` deadband) so heavy 4WD tires break static scrub friction without stalling near the target angle. |
| `xy_goal_tolerance` | *(inherited)* | `0.25` | m | Yes | Radius around the final waypoint that enters goal-arrival in-place heading alignment (exits with 1.25× hysteresis). Automatically read from `general_goal_checker.xy_goal_tolerance` if not explicitly set. |

### 3.5 ROS2 adapter, directional collision check, and diagnostics

| Parameter | `lqr.yaml` default | Adapter default | Units | Dynamic | Physical meaning & tuning effect |
|---|---|---|---|---|---|
| `use_collision_detection` | `true` | `true` | bool | Yes | Enables forward-rollout polygon/circle checking against `local_costmap` in the ROS2 adapter. When blocked, resets command state, throttles a warning (500 ms), and throws `nav2_core::NoValidControl` so Nav2 replans or runs recovery cleanly. |
| `use_dynamic_speed_regulation` | `true` | `true` | bool | Yes | Enables 4-stage escape-safe dynamic speed regulation: probes clearance along the predicted arc, computes a braking-envelope speed cap applied inside `core_` before `slew_clamp_linear()`, zeroes `w_target` during obstacle hold (`< min_regulated_linear_vel`), and runs a final post-regulation collision check. |
| `collision_check_horizon_s` | `0.50` | `0.50` | s | Yes | Simulation horizon ahead along `(v_cmd, w_cmd)` for the final collision check when currently collision-free. When already grazing a lethal cell, probes at least `0.25 m` linear or `0.35 rad` angular to verify whether the command exits collision. |
| `collision_check_dt` | `0.05` | `0.05` | s | Yes | Integration time step for trajectory rollout (`<= 0.05 s` ensures no 5 cm costmap cell is skipped at `0.50 m/s`). |
| `obstacle_probe_horizon_s` | `0.55` | `0.55` | s | Yes | Speed-scaled forward arc probe horizon (s) used by dynamic speed regulation (`d_probe = max(0.20, |v_actual| * obstacle_probe_horizon_s, d_stop_ref + 0.05)`) to measure distance-to-collision `d_col` along the nominal trajectory. |
| `braking_lag_time_s` | `0.12` | `0.20` | s | Yes | Effective linear braking lag time (s) used in the exact quadratic braking law $d_{\text{cell}} + v\, t_{\text{lag}} + v^2 / (2|a_{x,\min}|) = d_{\text{col}}$, yielding $v_{\text{cap}} = \frac{2\, d_{\text{net}}}{t_{\text{lag}} + \sqrt{t_{\text{lag}}^2 + 2\, d_{\text{net}} / |a_{x,\min}|}}$ with $d_{\text{net}} = \max(0, d_{\text{col}} - d_{\text{cell}})$. |
| `braking_cell_margin_m` | `0.025` | `0.025` | m | Yes | Discrete `local_costmap` cell quantization margin (m) added to the braking stopping distance. |
| `min_regulated_linear_vel` | `0.05` | `0.05` | m/s | Yes | Speed threshold below which dynamic speed regulation transitions into an in-place obstacle hold (`v_target = 0`, `w_target = 0`). |
| `obstacle_stop_grace_s` | `1.2` | `1.2` | s | Yes | Grace duration (s) to hold for transient/dynamic obstacles before throwing `nav2_core::NoValidControl` to trigger Nav2 replanning or `EscapeObstacle`. |
| `transform_tolerance` | `0.25` | `0.25` | s | Yes | TF2 lookup timeout; on `ExtrapolationException`, gracefully falls back to the latest available transform. |
| `publish_debug` | `true` | `true` | bool | Yes | Publishes a 9-element `std_msgs/Float64MultiArray` on `/vehkernel/lqr_debug`: `[e_y, e_theta, kappa_ref, v_cmd, w_ff, w_fb, w_cmd, segment_index, segment_reverse]`. |

---

## 4. Field-tuning case study: Wheeltec 4WD-Diff C50C

The baseline parameters in `lqr.yaml` were established through six structured live-hardware iterations (**v0 → v5**) on a Wheeltec 4WD-Diff chassis (`0.635 m × 0.680 m` footprint, front driven wheels + rear passive wheels, C50C V1.1 MCU, Raspberry Pi 5, LSLiDAR N10P, Orbbec Astra S, running `rtabmap` 3-DoF ICP + RGB-D localization in a cluttered indoor laboratory).

**Hardware vehicle profile limits (held strictly constant across all iterations)**:
`max_vel_x = 0.50 m/s`, `min_vel_x = -0.25 m/s`, `max_vel_theta = 1.0 rad/s`, `acc_lim_x = 0.8 m/s²`, `acc_lim_theta = 1.5 rad/s²`.

### 4.1 Identified open-loop plant dynamics (FOPDT)

From clean round-trip hardware telemetry (`cmd -> /odom`, 19,758 recorded samples with zero external velocity clipping), fitting a First-Order Plus Dead-Time (FOPDT) model $G(s) = \frac{K}{\tau s + 1} e^{-L s}$ yields:

| Channel | Transfer function $G(s)$ | DC gain $K$ | Time constant $\tau$ | Dead time $L$ | Fit RMSE | Upstream `velocity_smoother` lag |
|---|---|---|---|---|---|---|
| **Linear velocity** (`cmd_vx -> odom_vx`) | $\dfrac{0.988}{0.26s + 1} e^{-0.04s}$ | `0.988` | `260 ms` | `40 ms` | `0.0163 m/s` | `~70 ms` |
| **Angular velocity** (`cmd_wz -> odom_wz`) | $\dfrac{0.969}{0.26s + 1} e^{-0.08s}$ | `0.969` | `260 ms` | `80 ms` | `0.0764 rad/s` | `~140 ms` (slew-limited at `1.5 rad/s²`) |

**Key control-systems insight**: The C50C MCU tracks steady-state setpoints to within **97–99% accuracy** ($K \approx 1$), so no arbitrary feedforward scaling hack is needed. Instead, the dominant closed-loop constraint is the **total ~350–400 ms angular phase lag** caused by the chassis/inner-loop pole at $p = -1/0.26 = -3.85\text{ rad/s}$ plus the `80 ms` dead time and downstream `velocity_smoother` ramp.

### 4.2 Iteration progression (v0 → v5)

| Version | Configuration highlights | Observed hardware symptom | Proven root cause (from telemetry) | Engineering fix applied for next version |
|---|---|---|---|---|
| **v0** (initial deploy `ddd2435`) | `/odom`-based slew clamp, `RotationShimController`, `nav2_collision_monitor` (`FootprintStop` + `FootprintSlowdown 0.4×`), no prediction | Crawled at `2.7 cm/s` & `2.9°/s`, triggered `Failed to make progress` 5× in 105 s and aborted; bogus 180° spin attempts on reverse starts; rear corner trapped permanently | **Fixed-point deadlock**: `v_ss = 0.4(v_ss + 0.04) => 0.0267 m/s` when `/odom` slew clamping interacted with `0.4×` slowdown. `RotationShimController` ignored reverse path tangents. | Clamp slew against internal `last_cmd_`; replace `RotationShimController` with direction-aware alignment in `LqrControllerCore`; absorb `< 0.08 m` micro-reversals. |
| **v1** | `last_cmd_` slew, `Q=(28, 5), R=0.6`, `max_lateral_accel=0.60`, no prediction, `icp_odom` frozen plan, `FootprintApproach 0.6s` | Completed 13.4 s goal with zero deadlocks, but weaved violently (`e_y = ±27 cm`, `e_theta = ±47°`, 4 steering reversals); single-tick `-178°` heading spike at absorbed reversal | **400 ms total loop lag** destabilized aggressive `Q=(28,5), R=0.6`; double angular slew clamping (`lqr_core` + `velocity_smoother`); full `0.50 m/s` entry into `R=0.30 m` turns starved feedback headroom; freezing path in `icp_odom` accumulated `22.0 cm` drift vs `map`; absorbed jitter waypoint kept backwards chord. | Add `prediction_horizon_s=0.25`, `curvature_preview_dist=0.45`, `curvature_wz_fraction=0.65`, `max_lateral_accel=0.30`, `Q=(10, 4), R=1.0`; disable internal angular slew; track directly in `map`; drop absorbed jitter waypoints + wide-chord tangents. |
| **v2** | Prediction + preview + `map`-frame tracking + `Q=(10, 4), R=1.0`, still using `nav2_collision_monitor` (`FootprintApproach 0.6s`) | Tight `R=0.31 m` initial turn tracked within **`0.4–1.8 cm`** (`e_theta = 2.3°`), zero weaving, zero frame drift! However, drifted `-23 cm` at a sharp S-curve inflection into a front-right obstacle, then **froze for 140 s** even during reverse recovery. | (1) At S-curve inflection ($\kappa: -2.8 \to +1.35$), vehicle accelerated to `0.46 m/s` while `w_odom` lagged `-0.65 rad/s` behind `w_cmd = +1.0`. (2) Nav2's `FootprintApproach` checks `t = 0.0` *first* and sits downstream of `behavior_server`, blocking even safe reverse LQR, `EscapeObstacle`, and `BackUp`. | Add `yaw_rate_lag_threshold=0.35` to hold speed down across S-curve yaw reversals; disable `collision_monitor` for LQR (matching `rpp`/`mppi`); add **directional `local_costmap` forward-rollout** in `LqrController` that blocks entry into collision while allowing escape motions. |
| **v3** | Full v2 improvements + `yaw_rate_lag_threshold=0.35` + directional `local_costmap` binary collision check (`0.50 s` horizon, escape-safe) | **Full round-trip succeeded cleanly**: zero weaving, zero deadlocks, clean multi-cusp Reeds-Shepp reverse departures & parking, automatic tight-corner pause + 1 s replan. | Tracking error reduced to `1–6 cm`; remaining isolated `10–20 cm` peaks came purely from single-tick `rtabmap` loop-closure jumps, which LQR recovered cleanly without oscillating; binary `0.50 s` check still issued abrupt `NoValidControl` halts near tight doorways. | Replace binary `NoValidControl` halt with **4-stage dynamic speed regulation** (`e11f593`, then `8485922`). |
| **v4** | Quadratic dynamic speed regulation (`8485922`: `obstacle_probe_horizon_s: 0.55`, `braking_lag_time_s: 0.20`, `obstacle_stop_grace_s: 1.2`) | Unnecessary `hold_stop` events dropped from **`76%` (initial `e11f593` `v_nom`-coupled prototype) to `17.7%`**; smooth deceleration before obstacles. | Remaining `260–370 ms` MCU inner-loop lag still limited phase margin; constant-$R$ DARE amplified low-speed startup/creep steering feedback (`w_fb_rms` `1.96×` higher at low speed). | Tighten C50C MCU inner loop (Stage-A); retune `prediction_horizon_s: 0.15` & `braking_lag_time_s: 0.12` (`d918ed2`); add spatial-domain `gain_schedule_ref_speed: 0.25` (`b73738b`). |
| **v5** *(current default)* | Tuned C50C MCU inner loop (`53.5 / 25.7 ms`, $L=0$) + `prediction_horizon_s: 0.15` + `braking_lag_time_s: 0.12` + `gain_schedule_ref_speed: 0.25` | **`34.45 s` round-trip** (`4.34–5.37 cm` cruise $e_y$), `-46%` low-speed `w_fb_rms`, `0` grace timeouts on clean legs (clean G2: `0` aborts/recoveries), smooth `0.80 m/s²` resume after transient ghost obstacle. | Solved; see [MCU inner-loop tuning](mcu-inner-loop-tuning.md) and [Nav2 controller comparison](controller-comparison.md) for full A/B/C benchmark data. | Frozen as the validated `controller:=lqr` default. |

### 4.3 Quantitative hardware benchmark (v3 round-trip)

Measured live on Wheeltec 4WD-Diff C50C + Raspberry Pi 5 (`localization:=rtabmap`, `controller:=lqr`, `wheeltec-4wd-diff.toml` unchanged):

| Metric | v1 (pre-tuning) | v3 Leg 0 (1.47 m straight) | v3 Leg 2 (5.44 m outbound curve) | v3 Leg 3 (8.01 m Reeds-Shepp return, 2 cusps) |
|---|---|---|---|---|
| **Outcome** | Succeeded (heavy weave) | **Succeeded** | **Succeeded (12.87 s)** | **Succeeded (26.07 s)** |
| **Cross-track error $e_y$ RMS** | `16.4 cm` (peak `±27 cm`) | **`2.39 cm`** | **`6.56 cm`** *(1–4 cm cruise; 1× 10.6 cm RTAB-Map snap)* | **`5.8 cm` cruise** *(0.1–4.9 cm reverse arc; survived 20.1 cm RTAB-Map snap)* |
| **Heading error $e_\theta$ RMS** | `24.1°` (peak `±47°`) | **`1.7°`** | **`6.0°`** (-75% vs v1) | **`5.4°` cruise** |
| **Mid-path steering sign flips** | `4` (limit cycle) | **`0`** | **`0`** | **`0`** (clean cusp transitions) |
| **Collision / deadlock events** | `0` (oscillated near walls) | **`0`** | **`0`** | **`0`** (1× clean 0.3 s corner hold → 1 s replan → reverse park within `1.4–5.1 cm`) |
| **SITL Seam C reference (`test_sitl_lqr.py`)** | — | Forward: **`10.0 mm` RMS** | 180° Reeds-Shepp turnaround: **`15.1 mm` RMS** | Costmap obstacle halt: **`336.8 ms`** (4/4 pass) |

### 4.4 Design lesson: do not mask controller lag by inflating vehicle limits

During v1 analysis, raising the chassis profile's `acc_lim_theta` from `1.5` to `3.0 rad/s²` initially appeared tempting to make steering respond faster. That change was **explicitly rejected**:

- Vehicle profiles (`*.toml`) represent **physical chassis and MCU boundaries** (motor current headroom `MOT_OUT_MAX`, tire scrub torque, mechanical safety)—not controller tuning knobs.
- Closed-loop simulation on the identified C50C FOPDT plant proved that keeping `acc_lim_theta = 1.5 rad/s²` completely untouched while fixing phase lag (`prediction_horizon_s`), double slew clamping (`enable_angular_slew_limit: false`), and corner entry headroom (`curvature_preview_dist`, `curvature_wz_fraction`, `max_lateral_accel`) achieved `1.3–1.4 cm` simulated RMS and `1–6 cm` real-hardware cruise error without stressing the drivetrain or affecting `rpp` and `mppi`.

---

## 5. Practical tuning workflow for a new vehicle

When porting `controller:=lqr` to a different differential-drive or skid-steer chassis, follow this five-step sequence rather than guessing $Q/R$ weights blindly:

1. **Lock down physical limits first**: Verify `[limits]` in `vehicles/<name>.toml` sits cleanly below the MCU's `MOT_OUT_MAX` saturation ([Navigation guide](navigation.md#speed-limits-and-mot_out_max)). Never inflate vehicle limits to fix tracking oscillations.
2. **Measure real actuator lag (FOPDT)**: Run step tests or record `/cmd_vel` and `/odom` during a gentle drive and analyze with [`tools/nav/lqr_sysid.py`](../../tools/nav/lqr_sysid.py):
   ```bash
   python3 tools/nav/lqr_sysid.py fit-step <step_log.csv>
   python3 tools/nav/lqr_sysid.py eval-tracking <lqr_debug_log.jsonl>
   ```
   Estimate total closed-loop angular lag $T_{\text{lag}} \approx \tau_\omega + L_\omega + T_{\text{smoother}}$.
3. **Set delay compensation and cornering headroom**:
   - Initialize `prediction_horizon_s` to $0.6\text{–}0.8 \times T_{\text{lag}}$ (typically `0.15–0.30 s`).
   - Keep `enable_angular_slew_limit: false` when Nav2 `velocity_smoother` is enabled.
   - Start conservatively with `curvature_wz_fraction: 0.65`, `max_lateral_accel: 0.30`, and `curvature_preview_dist: 0.45`.
4. **Tune $Q/R$ live via dynamic parameters**: Keep `r_angular = 1.0`. Start from `(q_lateral = 14.0, q_heading = 5.0)` and monitor `/vehkernel/lqr_debug` (`[e_y, e_theta, kappa_ref, v_cmd, w_ff, w_fb, w_cmd, seg_idx, rev]`):
   - Increase `q_lateral` only until a 15 cm lateral offset converges briskly without overshoot.
   - Increase `q_heading` if the response oscillates or overshoots the centerline.
5. **Verify edge cases**: Test (a) an S-curve inflection (`yaw_rate_lag_threshold`), (b) a 180° Reeds-Shepp reverse turnaround (`min_in_place_angular_vel`, `heading_align_enter_rad`), and (c) an obstacle placed ahead on a tight corner (`collision_check_horizon_s`).

### Troubleshooting symptom table

| Observed symptom | Likely cause | Parameter / action |
|---|---|---|
| Sustained sinusoidal weaving along straightaways | Insufficient phase margin (`prediction_horizon_s` too small or `q_lateral` too high for plant lag) | Raise `prediction_horizon_s` (+0.05 s steps), lower `q_lateral`, or raise `q_heading`. |
| Cuts the inside of 90° turns early | `prediction_horizon_s` too large, or `curvature_window` smoothing out sharp apexes | Lower `prediction_horizon_s` (-0.05 s) or lower `curvature_window` (`5 -> 3`). |
| Drifts wide exiting tight turns or S-curve inflections | Insufficient steering headroom or chassis yaw-rate lag across curvature sign flip | Lower `curvature_wz_fraction` (`0.65 -> 0.55`), lower `max_lateral_accel`, or lower `yaw_rate_lag_threshold` (`0.35 -> 0.25`). |
| Robot stalls or creeps at start / goal approach | Tire static friction exceeds `v_min_lqr` / `min_approach_linear_velocity` / `min_in_place_angular_vel` | Raise `min_approach_linear_velocity` (`0.10 -> 0.12`) or `min_in_place_angular_vel` (`0.25 -> 0.30`). |
| Brief rocking back and forth on nearly straight path | Path smoother introduced micro-reversals shorter than a few cm | Raise `min_reversal_segment_length` slightly (`0.08 -> 0.10`). |
| Stops too late before obstacles at higher speeds (`> 0.6 m/s`) | Fixed `collision_check_horizon_s` (`0.50 s`) shorter than braking distance | Increase `collision_check_horizon_s` to at least $v_{\max} / |a_{x,\min}| + 0.15\text{ s}$. |

---

## 6. Future optimization roadmap

Evaluating candidate control-system upgrades against the exact identified Wheeltec C50C FOPDT plant ($G_v(s), G_\omega(s)$) highlights where the largest remaining performance gains lie:

| Optimization candidate | Control-theory mechanism | Expected gain (on C50C FOPDT) | Trade-offs / prerequisites |
|---|---|---|---|
| **1. 3-State Augmented LQR + Smith Predictor + Inverse-Pole Feedforward** | Augment state to $x = [e_y,\, e_\theta,\, e_\omega]^T$ modeling $\tau_\omega = 0.26\text{ s}$ explicitly in the DARE; add dead-time Smith predictor ($L_\omega = 80\text{ ms}$) and derivative feedforward $\omega_{\text{ff}} = \omega_{\text{ref}} + \tau_\omega \dot{\omega}_{\text{ref}}$ | **−20% to −24% S-curve RMS** (`1.27 -> 0.97 cm` at `0.50 m/s`; `1.56 -> 1.27 cm` at `0.80 m/s`); faster disturbance rejection | Requires accurate per-vehicle $\tau_\omega$ identification; upper bound still capped by `1.5 rad/s²` smoother saturation; needs careful `d(kappa)/ds` smoothing to avoid amplifying waypoint noise. |
| **2. Higher cruise speed (`0.70–0.80 m/s`) + speed-adaptive collision horizon** | Raise straightaway `max_vel_x` while keeping cornering regulated by `max_lateral_accel` + `curvature_preview_dist` + `yaw_rate_lag_threshold`; scale collision horizon to $\max(0.50,\; |v|/|a_{x,\min}| + t_{\text{lag}})$ | **−22% straight settling time** (`3.85 -> 3.00 s` from 15 cm offset, since $\dot{e}_y = v e_\theta$ has higher controllability at speed); S-curve RMS stays `~1.56 cm` | Must verify MCU `MOT_OUT_MAX` headroom, braking clearance in narrow corridors, and dynamic `collision_check_horizon_s` scaling. |
| **3. Tighten C50C MCU inner velocity loop ($\tau: 260 \to 80\text{–}120\text{ ms}$) — Completed on C50C** | Tune firmware wheel-speed / gyro yaw-rate PI bandwidth on the MCU ([Spec 0009](../specs/0009-body-velocity-control.md)) | **~2× outer-loop control bandwidth**; enables higher `q_lateral` and crisp high-speed S-curves across *all* controllers (`rpp`, `mppi`, `lqr`) | Firmware-level tuning (separate from Nav2); verified live on C50C (see Section 6.1). |
| **4. Smooth `rtabmap` loop-closure jumps (`map -> icp_odom`)** | Low-pass or bounded-slew filter on `map -> icp_odom` pose corrections (or rely on ICP odometry continuity with gradual drift absorption) | Eliminates **~80% of real-world peak $e_y$ excursions** (single-tick `10–20 cm` SLAM snaps currently dominate v3's worst-case error) | Careful validation needed so localization corrections still converge promptly in tight doorways. |

### 6.1 Completed: C50C MCU inner-loop tuning (Roadmap #3)

Live firmware tuning on the Wheeltec C50C MCU (`MOT_DEADZONE=0.03`, `MOT_SPD_FF=0.035`, `MOT_SPD_P=0.025`, `MOT_SPD_I=0.20`, `RATE_YAW_P=1.0`, `RATE_YAW_I=2.5`) reduced the identified FOPDT plant lag from `334/371 ms` down to:

- **`cmd_vel -> odom`**: $\tau_v = 53.5\text{ ms}$, $\tau_\omega = 25.7\text{ ms}$, $L = 0\text{ ms}$.
- **`cmd_vel_nav -> odom`** (including `velocity_smoother`): $\tau_\omega = 147\text{ ms}$.

Accordingly, `lqr.yaml` updates `prediction_horizon_s` from `0.20` to `0.15` and `braking_lag_time_s` from `0.20` to `0.12`, and `rpp.yaml` updates `lookahead_time` from `1.5` to `1.15` and `min_lookahead_dist` from `0.35` to `0.28`. See [MCU inner-loop tuning](mcu-inner-loop-tuning.md) for the full diagnostic breakdown and [Nav2 controller comparison](controller-comparison.md) for the resulting A/B/C hardware benchmark.
