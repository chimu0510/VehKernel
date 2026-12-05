# LQR Path Controller Design and Tuning Reference

Vehkernel includes a deterministic, gain-scheduled discrete-time **Linear Quadratic Regulator (LQR)** path-tracking controller (`vehkernel_lqr_controller::LqrController`), selectable at launch via `controller:=lqr` ([Spec 0020](../specs/0020-lqr-path-controller.md), [ADR-0029](../adr/0029-vehicle-profile-and-pluggable-navigation.md)).

This reference documents the controller's architecture, control-theoretic formulation, complete parameter table, five-step tuning workflow for new vehicles, and troubleshooting guide. For the Wheeltec 4WD-Diff C50C field-tuning progression (v0–v5), identified FOPDT plant dynamics, apples-to-apples A/B/C hardware benchmark against `rpp` and `mppi`, and optimization roadmap, see [Controller Benchmark](../reports/controller-benchmark.md) and [MCU Inner-Loop Tuning](../operations/mcu-inner-loop-tuning.md).

```bash
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=wheeltec-4wd-diff \
  localization:=rtabmap \
  mode:=localization \
  map:=office \
  controller:=lqr
```

> [!NOTE]
> **Isolation guarantee**: All LQR code and parameters live exclusively in `bridge/vehkernel_lqr_controller/`, [`bridge/vehkernel_bringup/params/controllers/lqr.yaml`](../../bridge/vehkernel_bringup/params/controllers/lqr.yaml), and the `ctrl == "lqr"` branch of [`profile.py`](../../bridge/vehkernel_bringup/vehkernel_bringup/profile.py). Selecting `controller:=rpp` or `controller:=mppi` is completely unaffected.

---

## 1. Architecture Overview

Because the C50C MCU already closes wheel speeds and gyroscope yaw rate in hardware ([ADR-0013](../adr/0013-control-chain-and-vehicle-models.md), [Spec 0009](../specs/0009-body-velocity-control.md)), the robot behaves from the companion computer's perspective as a well-characterized differential-drive kinematic plant with a measurable first-order actuator lag. `LqrController` separates global path generation, deterministic Frenet-frame tracking, and directional safety checking into clean layers:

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
| **Companion CPU load** | Very low | High (600 rollouts x horizon per tick) | Very low ($O(1)$ gain table lookup, zero allocations per tick) |
| **Best use case** | Simple open-space baseline | Dense dynamic clutter needing local path deformation | Precision tracking, repeatable benchmarking, control-system tuning |

---

## 2. Control-Theoretic Design

### 2.1 Frenet-Frame Error Model and Gain-Scheduled DARE

`base_link` sits on the driven wheel axle centerline (the instantaneous center of rotation, where lateral body velocity $v_y \equiv 0$). Projecting `base_link` onto the active monotonic path segment yields two Frenet error states:

- **$e_y$ (m)**: signed cross-track distance from `base_link` to the closest interpolated point on the reference path (positive to the left of the reference tangent).
- **$e_\theta = \mathrm{wrap}(\theta - \theta_{\text{ref}})$ (rad)**: signed heading error relative to the segment tangent (shifted by $\pi$ on reverse segments so $e_\theta = 0$ means the rear of the vehicle points along the reverse travel direction).

Linearizing around longitudinal speed $v$ (valid for $|v| \ge v_{\min,\text{lqr}}$ and small $e_\theta$) gives the kinematic error dynamics:

$$\dot{e}_y = v\, e_\theta, \qquad \dot{e}_\theta = \omega - v\, \kappa_{\text{ref}}$$

Discretizing with controller period $T_s = 1 / f_{\text{ctrl}}$ (`0.05 s` at `20 Hz`) yields the linear discrete-time plant:

$$A(v) = \begin{bmatrix} 1 & v\, T_s \\ 0 & 1 \end{bmatrix}, \qquad B = \begin{bmatrix} 0 \\ T_s \end{bmatrix}$$

Minimizing the infinite-horizon quadratic cost

$$J = \sum_{k=0}^{\infty} \left( q_y\, e_{y,k}^2 + q_\theta\, e_{\theta,k}^2 + R_{\text{eff}}(|v|)\, \omega_{\text{fb},k}^2 \right)$$

produces the optimal feedback gain $K(|v|) = [k_y(|v|),\; k_\theta(|v|)]$ via the 2x2 discrete-time algebraic Riccati equation (DARE). When `gain_schedule_ref_speed` ($v_{\text{ref}} > 0$) is configured (`0.25 m/s` in `lqr.yaml`, preserving full cornering/cruise stiffness above `0.25 m/s` while tapering low-speed startup/creep gains), `GainTable` scales the steering-effort weight by

$$R_{\text{eff}}(|v|) = r_\omega \left(\frac{\max(|v|,\, v_{\text{ref}})}{|v|}\right)^2$$

and linearly tapers $[k_y, k_\theta]$ from `v_min_lqr` down to zero for $|v| < v_{\min,\text{lqr}}$. For $|v| \le v_{\text{ref}}$, this yields **spatial-domain speed invariance**: $k_y(|v|) \propto |v|$ and $k_\theta(|v|) \propto |v|$, keeping spatial stiffness $k_y / |v|$ and damping ratio $\zeta$ constant across speed so slowing down never tightens turning radius $R = v/\omega$ or amplifies low-speed steering jerk. For $|v| > v_{\text{ref}}$, $R_{\text{eff}} = r_\omega$ caps high-speed bandwidth cleanly (setting `gain_schedule_ref_speed: 0.0` restores classic constant-$R$ DARE). At `configure()` (and on dynamic parameter changes), `GainTable` solves the DARE across `gain_table_bins` uniform speeds in $[v_{\min,\text{lqr}}, \max(|v_{\max}|, |v_{\min}|)]$. At runtime, each 20 Hz tick performs an $O(1)$ linear interpolation with zero heap allocations.

The steering law combines **curvature feedforward** with **gain-scheduled feedback**:

$$\omega_{\text{ff}} = v_{\text{cmd}}\, \kappa_{\text{ref}}$$

$$\omega_{\text{fb}} = -\mathrm{sign}(v_{\text{cmd}})\, k_y(|v_{\text{cmd}}|)\, e_y - k_\theta(|v_{\text{cmd}}|)\, e_\theta$$

$$\omega_{\text{cmd}} = \mathrm{clamp}\!\left(\omega_{\text{ff}} + \omega_{\text{fb}},\; -\omega_{\max},\; \omega_{\max}\right)$$

> [!IMPORTANT]
> **Why `sign(v_cmd)` is essential in reverse**: When backing up ($v < 0$), $\dot{e}_y = v\, e_\theta$ flips sign. Negating $k_y$ when $v_{\text{cmd}} < 0$ preserves negative feedback; omitting the sign flip turns lateral correction into positive feedback and immediately diverges on Reeds-Shepp reverse segments.

### 2.2 Decoupled Longitudinal Velocity Profile and Braking-Envelope Preview

Keeping longitudinal speed $v_{\text{cmd}}$ decoupled from the angular Riccati law allows predictable pole placement while respecting physical chassis bounds. Each tick computes the target speed magnitude as the minimum of four constraints:

1. **Curvature bound with feedback headroom**:
   $$|v| \le \min\!\left(v_{\max,\text{dir}},\; \sqrt{\frac{a_{y,\max}}{|\kappa_{\text{preview}}| + \varepsilon}},\; \frac{\alpha_{\omega}\, \omega_{\max}}{|\kappa_{\text{preview}}| + \varepsilon}\right)$$
   where $\kappa_{\text{preview}}$ is the peak curvature across a forward preview window `max(curvature_preview_dist, braking_envelope)` meters ahead, and $\alpha_\omega =$ `curvature_wz_fraction` reserves $(1 - \alpha_\omega)\,\omega_{\max}$ of yaw-rate authority strictly for LQR feedback.
2. **Stop / cusp deceleration ramp**:
   $$|v| \le \max\!\left(v_{\min,\text{approach}},\; \sqrt{2\, |a_{x,\min}|\, d_{\text{rem}}}\right)$$
   decelerating smoothly into Reeds-Shepp cusps or the final goal.
3. **Large-error linearization guard**: linearly tapers $|v|$ toward `v_min_lqr` whenever $|e_\theta| > \theta_{\text{slow}}$ or $|e_y| > y_{\text{slow}}$ so the small-angle linearization remains valid during disturbance recovery.
4. **Yaw-rate tracking lag guard**: after computing raw steering $\omega_{\text{raw}}$, if measured yaw rate lags behind command by more than `yaw_rate_lag_threshold` ($|\omega_{\text{raw}} - \omega_{\text{odom}}| > \Delta\omega_{\text{lag}}$)—typically across an S-curve curvature sign flip—linear speed scales down toward `v_min_lqr` (decaying linearly over `0.65 rad/s`) until chassis yaw rate catches up, then recomputes $\omega_{\text{ff}}$ and $\omega_{\text{fb}}$.

### 2.3 Four-Stage Escape-Safe Dynamic Speed Regulation

When `use_dynamic_speed_regulation` is enabled, the ROS2 adapter prevents abrupt `NoValidControl` halts near obstacles using four ordered stages:

1. **Forward-arc probe**: probes `local_costmap` along the nominal trajectory over `d_probe = max(0.20, |v_actual| * obstacle_probe_horizon_s, d_stop_ref + 0.05)` to measure distance-to-collision $d_{\text{col}}$.
2. **Quadratic braking-envelope cap**: computes a speed cap using the exact quadratic braking law with `braking_lag_time_s` ($t_{\text{lag}}$) and `braking_cell_margin_m` ($d_{\text{cell}}$), applied inside `core_` before `slew_clamp_linear()`:
   $$v_{\text{cap}} = \frac{2\, d_{\text{net}}}{t_{\text{lag}} + \sqrt{t_{\text{lag}}^2 + 2\, d_{\text{net}} / |a_{x,\min}|}}, \qquad d_{\text{net}} = \max(0,\, d_{\text{col}} - d_{\text{cell}})$$
3. **Curvature-preserving `hold_stop`**: if $v_{\text{cap}} < \text{min\_regulated\_linear\_vel}$, transitions to an in-place obstacle hold (`v_target = 0`, `w_target = 0`) for up to `obstacle_stop_grace_s` (1.2 s) so transient obstacles clear without triggering premature recovery.
4. **Post-regulation directional collision check**: rolls out `(v_cmd, w_cmd)` over `collision_check_horizon_s`; if already grazing a lethal cell, probes at least `0.25 m` linear or `0.35 rad` angular to allow escape motions that clear collision, and throws `nav2_core::NoValidControl` only if blocked after grace expires.

### 2.4 Five Practical Hardware Mechanisms

1. **Internal command slew-clamping (`last_cmd_`) instead of `/odom` slew-clamping**: prevents fixed-point deadlocks when tire stiction or actuator lag keeps measured speed below commanded speed.
2. **Kinematic pose prediction (`prediction_horizon_s`)**: evaluates Frenet errors and curvature at `step_unicycle(current_pose, v_odom, w_odom, prediction_horizon_s)` to provide phase lead over smoother + transport + MCU lag.
3. **Single-point angular slew enforcement (`enable_angular_slew_limit: false`)**: relies on Nav2's downstream `velocity_smoother` as the single owner of `acc_lim_theta`, avoiding double slew-limiting phase lag.
4. **Built-in direction-aware heading alignment & micro-reversal absorption**: hysteresis-based alignment (`heading_align_enter_rad` / `heading_align_exit_rad`) handles both forward and reverse segments natively, while `PathSegmenter` drops smoother-induced micro-reversals shorter than `min_reversal_segment_length`.
5. **`/plan`-frame tracking**: tracks directly in `/plan`'s native frame (`map`) so `map -> icp_odom` SLAM updates never detach a frozen local path.

---

## 3. Parameter Reference

All parameters are under `controller_server.ros__parameters.FollowPath.*` in [`bridge/vehkernel_bringup/params/controllers/lqr.yaml`](../../bridge/vehkernel_bringup/params/controllers/lqr.yaml). Parameters marked **Dynamic = Yes** can be tuned live with `ros2 param set /controller_server FollowPath.<param> <value>` (changing LQR weights or speed limits automatically rebuilds the DARE gain table).

### 3.1 Vehicle Kinematic Limits (Overlaid Automatically by `profile.py`)

`profile.py` overwrites these six parameters from the active vehicle profile's `[limits]` section at launch time:

| Parameter | `lqr.yaml` default | Overlaid from profile | Units | Dynamic | Physical role |
|---|---|---|---|---|---|
| `vx_max` | `0.5` | `limits.max_vel_x` | m/s | Yes | Maximum forward linear speed. |
| `vx_min` | `-0.3` | `limits.min_vel_x` | m/s | Yes | Maximum reverse linear speed (negative). |
| `wz_max` | `1.5` | `limits.max_vel_theta` | rad/s | Yes | Maximum angular velocity magnitude (also sets feedforward + feedback saturation cap). |
| `ax_max` | `1.0` | `limits.acc_lim_x` | m/s^2 | Yes | Maximum forward linear acceleration for internal slew clamp. |
| `ax_min` | `-1.0` | `limits.decel_lim_x` | m/s^2 | Yes | Maximum deceleration (negative); also governs stop/cusp braking distance $\sqrt{2|a_{x,\min}|d_{\text{rem}}}$. |
| `az_max` | `2.0` | `limits.acc_lim_theta` | rad/s^2 | Yes | Internal angular slew limit (active only when `enable_angular_slew_limit: true`). |

### 3.2 LQR Weights and Gain Table

Closed-loop poles depend only on the **ratios** $q_y / r_\omega$ and $q_\theta / r_\omega$. Keeping `r_angular = 1.0` as the reference unit makes `q_lateral` and `q_heading` intuitive to compare.

| Parameter | `lqr.yaml` default | Core default | Units | Dynamic | Physical meaning & tuning effect |
|---|---|---|---|---|---|
| `q_lateral` | `14.0` | `15.0` | 1/m^2 | Yes | Cross-track error weight $q_y$. Raising `q_lateral` speeds centerline convergence ($\omega_n$), but excessive values induce weaving under lag. Typical range: `6.0–20.0`. |
| `q_heading` | `5.0` | `3.0` | 1/rad^2 | Yes | Heading error weight $q_\theta$. Acts primarily as **damping** ($\zeta$) for the lateral loop because $\dot{e}_y = v\, e_\theta$. Typical range: `2.0–8.0`. |
| `r_angular` | `1.0` | `1.0` | s^2/rad^2 | Yes | Steering effort weight $r_\omega$. Raising `r_angular` softens both $k_y$ and $k_\theta$. Keep at `1.0` and tune `q_lateral` / `q_heading`. |
| `gain_schedule_ref_speed` | `0.25` | `0.0` | m/s | Yes | Spatial-domain gain scheduling reference speed $v_{\text{ref}}$. Above $v_{\text{ref}}$, $R_{\text{eff}} = r_\omega$; below $v_{\text{ref}}$, $R_{\text{eff}}$ scales as $(\max(\|v\|, v_{\text{ref}})/\|v\|)^2$ to keep spatial stiffness $k_y/\|v\|$ constant. `0.0` disables scaling. |
| `v_min_lqr` | `0.12` | `0.08` | m/s | Yes | Lower speed bound of the gain table and speed floor for error/lag slowdowns. Prevents DARE gain blowup as $v \to 0$ and overcomes static tire friction. |
| `gain_table_bins` | `32` | `32` | count | Yes | Number of uniform speed grid points in $[v_{\min,\text{lqr}}, v_{\max}]$ pre-solved at configure time (`>= 2`). |
| `enable_curvature_feedforward` | *(omitted from `lqr.yaml`; inherits `LqrConfig` default `true`)* | `true` | bool | Yes | Enables $\omega_{\text{ff}} = v_{\text{cmd}}\kappa_{\text{ref}}$. Keep `true` in production; set `false` only for controlled A/B benchmarking. |

### 3.3 Delay Compensation, Curve Speed Regulation, and Lag Guards

| Parameter | `lqr.yaml` default | Core default | Units | Dynamic | Physical meaning & tuning effect |
|---|---|---|---|---|---|
| `prediction_horizon_s` | `0.15` | `0.0` | s | Yes | Kinematic look-ahead time used to predict `base_link` pose before computing Frenet errors and curvature. Set near **60–80% of total closed-loop angular lag** (`0.15 s` for tuned C50C; `0.20–0.30 s` on untuned `260 ms` firmware). |
| `max_lateral_accel` | `0.30` | `0.60` | m/s^2 | Yes | Centripetal acceleration cap $v \le \sqrt{a_{y,\max}/|\kappa|}$. At $R = 0.30\text{ m}$, `0.30` caps corner speed to `0.30 m/s`. |
| `curvature_wz_fraction` | `0.65` | `1.0` | ratio (0, 1] | Yes | Fraction of `wz_max` available to curvature feedforward when bounding curve speed, reserving $(1 - \alpha_\omega)$ strictly for LQR feedback. |
| `curvature_preview_dist` | `0.45` | `0.0` | m | Yes | Minimum forward arc length scanned for peak upcoming curvature (effective window uses `max(curvature_preview_dist, braking_envelope)`). |
| `enable_angular_slew_limit` | `false` | `true` | bool | Yes | Enables internal angular slew clamping using `az_max`. Keep `false` when Nav2 `velocity_smoother` is active. |
| `yaw_rate_lag_threshold` | `0.35` | `0.35` | rad/s | Yes | Triggers temporary speed reduction toward `v_min_lqr` whenever $\|\omega_{\text{raw}} - \omega_{\text{odom}}\|$ exceeds this threshold (full taper over an additional `0.65 rad/s`). `0.0` disables. |
| `slowdown_heading_error` | `0.55` | `0.35` | rad | Yes | Heading error threshold (~31.5 deg) above which linear speed tapers toward `v_min_lqr`. |
| `slowdown_lateral_error` | `0.30` | `0.20` | m | Yes | Lateral error threshold above which linear speed tapers toward `v_min_lqr`. |

### 3.4 Path Geometry, Cusps, and Heading Alignment

| Parameter | `lqr.yaml` default | Core default | Units | Dynamic | Physical meaning & tuning effect |
|---|---|---|---|---|---|
| `min_turning_radius` | `0.30` | `0.30` | m | Yes | Clamps estimated curvature to $\|\kappa_{\text{ref}}\| \le 1 / R_{\min}$. Match `SmacPlannerHybrid.minimum_turning_radius`. |
| `curvature_window` | `5` | `3` | points | Yes | Half-window (waypoints) for 3-point Menger curvature smoothing and symmetric tangent chord half-stride `max(1, curvature_window / 2)`. |
| `min_reversal_segment_length` | `0.08` | `0.08` | m | Yes | Absorbs spurious direction flips shorter than this length caused by global path smoothing. |
| `cusp_tolerance` | `0.08` | `0.08` | m | Yes | Remaining arc length before a Reeds-Shepp cusp at which the controller commands a clean stop before advancing segments. |
| `min_approach_linear_velocity` | `0.10` | `0.05` | m/s | Yes | Minimum speed during final cusp/goal deceleration ramp (`0.10 m/s` overcomes 4WD tire stiction). |
| `goal_heading_kp` | `2.0` | `1.8` | 1/s | Yes | Proportional gain during startup/cusp path heading alignment and final goal-arrival in-place rotation. |
| `heading_align_enter_rad` | `0.65` | `0.65` | rad | Yes | Hysteresis entry threshold (~37 deg) to pause linear motion and align in place. Must exceed `heading_align_exit_rad`. |
| `heading_align_exit_rad` | `0.25` | `0.25` | rad | Yes | Hysteresis exit threshold (~14 deg) to hand back control to coupled LQR tracking. |
| `min_in_place_angular_vel` | `0.25` | `0.25` | rad/s | Yes | Minimum angular rate floor during in-place alignment (tapered smoothly inside the `0.02–0.05 rad` deadband). |
| `xy_goal_tolerance` | *(inherited)* | `0.25` | m | Yes | Radius around the final waypoint entering goal-arrival alignment (read from `general_goal_checker.xy_goal_tolerance`). |

### 3.5 ROS2 Adapter, Directional Collision Check, and Diagnostics

| Parameter | `lqr.yaml` default | Adapter default | Units | Dynamic | Physical meaning & tuning effect |
|---|---|---|---|---|---|
| `use_collision_detection` | `true` | `true` | bool | Yes | Enables forward-rollout checking against `local_costmap`. Throws `nav2_core::NoValidControl` when blocked. |
| `use_dynamic_speed_regulation` | `true` | `true` | bool | Yes | Enables 4-stage escape-safe dynamic speed regulation. |
| `collision_check_horizon_s` | `0.50` | `0.50` | s | Yes | Rollout horizon ahead along `(v_cmd, w_cmd)` when collision-free (probes `>= 0.25 m` or `>= 0.35 rad` when grazing). |
| `collision_check_dt` | `0.05` | `0.05` | s | Yes | Integration step for trajectory rollout (`<= 0.05 s` avoids skipping 5 cm cells at `0.50 m/s`). |
| `obstacle_probe_horizon_s` | `0.55` | `0.55` | s | Yes | Speed-scaled forward-arc probe horizon (s) for dynamic speed regulation. |
| `braking_lag_time_s` | `0.12` | `0.20` | s | Yes | Effective linear braking lag time (s) in the quadratic braking law. |
| `braking_cell_margin_m` | `0.025` | `0.025` | m | Yes | Discrete `local_costmap` cell quantization margin (m) added to braking distance. |
| `min_regulated_linear_vel` | `0.05` | `0.05` | m/s | Yes | Speed threshold below which regulation enters in-place obstacle hold (`v_target = 0`, `w_target = 0`). |
| `obstacle_stop_grace_s` | `1.2` | `1.2` | s | Yes | Grace duration (s) to hold for transient obstacles before throwing `nav2_core::NoValidControl`. |
| `transform_tolerance` | `0.25` | `0.25` | s | Yes | TF2 lookup timeout (falls back to latest available transform on `ExtrapolationException`). |
| `publish_debug` | `true` | `true` | bool | Yes | Publishes a 9-element `std_msgs/Float64MultiArray` on `/vehkernel/lqr_debug`: `[e_y, e_theta, kappa_ref, v_cmd, w_ff, w_fb, w_cmd, segment_index, segment_reverse]`. |

---

## 4. Tuning Workflow for a New Vehicle

Follow this five-step sequence rather than guessing $Q/R$ weights blindly:

1. **Lock down physical limits first**: Verify `[limits]` in `vehicles/<name>.toml` sits cleanly below MCU `MOT_OUT_MAX` saturation ([Navigation Architecture](navigation-architecture.md#mot_out_max-speed-limit-sizing)). Never inflate vehicle limits to mask controller lag.
2. **Measure real actuator lag (FOPDT)**: Record `/cmd_vel` and `/odom` during step tests and analyze with [`tools/nav/lqr_sysid.py`](../../tools/nav/lqr_sysid.py):
   ```bash
   python3 tools/nav/lqr_sysid.py fit-step <step_log.csv>
   python3 tools/nav/lqr_sysid.py eval-tracking <lqr_debug_log.jsonl>
   ```
   Estimate total closed-loop angular lag $T_{\text{lag}} \approx \tau_\omega + L_\omega + T_{\text{smoother}}$.
3. **Set delay compensation and cornering headroom**:
   - Initialize `prediction_horizon_s` to $0.6\text{–}0.8 \times T_{\text{lag}}$ (typically `0.15–0.30 s`).
   - Keep `enable_angular_slew_limit: false` when Nav2 `velocity_smoother` is enabled.
   - Start conservatively with `curvature_wz_fraction: 0.65`, `max_lateral_accel: 0.30`, and `curvature_preview_dist: 0.45`.
4. **Tune $Q/R$ live via dynamic parameters**: Keep `r_angular = 1.0`. Start from `(q_lateral = 14.0, q_heading = 5.0)` and monitor `/vehkernel/lqr_debug`:
   - Increase `q_lateral` only until a 15 cm lateral offset converges briskly without overshoot.
   - Increase `q_heading` if the response oscillates or overshoots the centerline.
5. **Verify edge cases**: Test (a) an S-curve inflection (`yaw_rate_lag_threshold`), (b) a 180 deg Reeds-Shepp reverse turnaround (`min_in_place_angular_vel`, `heading_align_enter_rad`), and (c) an obstacle placed ahead on a tight corner (`collision_check_horizon_s`).

### Troubleshooting Symptom Table

| Observed symptom | Likely cause | Parameter / action |
|---|---|---|
| Sustained sinusoidal weaving along straightaways | Insufficient phase margin (`prediction_horizon_s` too small or `q_lateral` too high for plant lag) | Raise `prediction_horizon_s` (+0.05 s steps), lower `q_lateral`, or raise `q_heading`. |
| Cuts the inside of 90 deg turns early | `prediction_horizon_s` too large, or `curvature_window` smoothing out sharp apexes | Lower `prediction_horizon_s` (-0.05 s) or lower `curvature_window` (`5 -> 3`). |
| Drifts wide exiting tight turns or S-curve inflections | Insufficient steering headroom or chassis yaw-rate lag across curvature sign flip | Lower `curvature_wz_fraction` (`0.65 -> 0.55`), lower `max_lateral_accel`, or lower `yaw_rate_lag_threshold` (`0.35 -> 0.25`). |
| Robot stalls or creeps at start / goal approach | Tire static friction exceeds `v_min_lqr` / `min_approach_linear_velocity` / `min_in_place_angular_vel` | Raise `min_approach_linear_velocity` (`0.10 -> 0.12`) or `min_in_place_angular_vel` (`0.25 -> 0.30`). |
| Brief rocking back and forth on nearly straight path | Path smoother introduced micro-reversals shorter than a few cm | Raise `min_reversal_segment_length` slightly (`0.08 -> 0.10`). |
| Stops too late before obstacles at higher speeds (`> 0.6 m/s`) | Fixed `collision_check_horizon_s` (`0.50 s`) shorter than braking distance | Increase `collision_check_horizon_s` to at least $v_{\max} / \|a_{x,\min}\| + 0.15\text{ s}$. |
