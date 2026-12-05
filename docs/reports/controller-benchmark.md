# Nav2 Controller Evolution & Hardware Benchmark Report

This report consolidates the field-tuning progression (v0–v5) of Vehkernel's LQR path controller, the controller-specific tuning rationale for `rpp`, `mppi`, and `lqr`, the apples-to-apples A/B/C hardware benchmark on the Stage-A tuned Wheeltec 4WD-Diff **C50C V1.1** testbed, and the future optimization roadmap ([ADR-0029](../adr/0029-vehicle-profile-and-pluggable-navigation.md), [Spec 0020](../specs/0020-lqr-path-controller.md), [C50C Inner-Loop Stage-A Report](c50c-inner-loop-stage-a.md)).

## 1. Shared Navigation Architecture & Testbed Profile

All three launch-selectable controllers (`controller:=rpp|mppi|lqr`) run downstream of the same global planner and safety behaviors ([Navigation Architecture](../reference/navigation-architecture.md)):

- **Global planner**: `SmacPlannerHybrid` (`REEDS_SHEPP` motion model) generates oriented, collision-free forward and reverse paths with cusps.
- **Local costmap**: `local_costmap.inflation_layer.enabled` is **`false` for all three controllers** on asymmetric polygon footprints (`mppi` adds `footprint_padding: 0.025`, while `rpp`/`lqr` use `0.0`). Raising `nav2_base.yaml`'s `inflation_radius: 0.60 -> 0.65` (> `0.623 m` padded circumscribed radius) satisfies Nav2's `computeCircumscribedCost` validation queried by MPPI's `CostCritic`.
- **Global costmap**: 2D costmap without `voxel_layer`, keeping global replanning lightweight on Raspberry Pi 5.
- **Recovery & collision monitor**: `nav2_collision_monitor` remains disabled across all three controllers so `EscapeObstacle` and reverse Reeds-Shepp segments are never locked out at $t = 0$.

> [!NOTE]
> **Shipped vs. Hardware Testbed Profile Limits**: The shipped [`bridge/vehkernel_bringup/vehicles/wheeltec-4wd-diff.toml`](../../bridge/vehkernel_bringup/vehicles/wheeltec-4wd-diff.toml) defines conservative defaults (`max_vel_x = 0.35`, `min_vel_x = -0.20`, `max_vel_theta = 1.0`, `acc_lim_x = 0.6`, `acc_lim_theta = 1.2`). All indoor hardware trials and A/B/C benchmarks below were executed with the testbed's user override profile (`~/.config/vehkernel/vehicles/wheeltec-4wd-diff.toml`) holding **`max_vel_x = 0.50 m/s`, `min_vel_x = -0.25 m/s`, `max_vel_theta = 1.0 rad/s`, `acc_lim_x = 0.8 m/s^2`, `acc_lim_theta = 1.5 rad/s^2`** strictly constant across every controller and iteration.

---

## 2. LQR Field-Tuning Progression (v0–v5)

### 2.1 Identified Open-Loop Plant Dynamics (Pre-Stage-A FOPDT)

Before C50C Stage-A inner-loop tuning ([MCU Inner-Loop Tuning](../operations/mcu-inner-loop-tuning.md)), clean round-trip hardware telemetry (`cmd -> /odom`, 19,758 samples with zero external velocity clipping) fit the following First-Order Plus Dead-Time (FOPDT) plant $G(s) = \frac{K}{\tau s + 1} e^{-L s}$:

| Channel | Transfer function $G(s)$ | DC gain $K$ | Time constant $\tau$ | Dead time $L$ | Fit RMSE | Upstream `velocity_smoother` lag |
|---|---|---|---|---|---|---|
| **Linear velocity** (`cmd_vx -> odom_vx`) | $\dfrac{0.988}{0.26s + 1} e^{-0.04s}$ | `0.988` | `260 ms` | `40 ms` | `0.0163 m/s` | `~70 ms` |
| **Angular velocity** (`cmd_wz -> odom_wz`) | $\dfrac{0.969}{0.26s + 1} e^{-0.08s}$ | `0.969` | `260 ms` | `80 ms` | `0.0764 rad/s` | `~140 ms` (slew-limited at `1.5 rad/s^2`) |

The C50C MCU tracked steady-state setpoints to **97–99% accuracy** ($K \approx 1$), so the dominant closed-loop constraint was the **~350–400 ms total angular phase lag** from the `260 ms` pole, `80 ms` dead time, and downstream `velocity_smoother` ramp.

### 2.2 Iteration Progression (v0 -> v5)

| Version | Configuration highlights | Observed hardware symptom | Proven root cause (from telemetry) | Engineering fix applied for next version |
|---|---|---|---|---|
| **v0** (`ddd2435`) | `/odom`-based slew clamp, `RotationShimController`, `nav2_collision_monitor` (`FootprintStop` + `FootprintSlowdown 0.4x`), no prediction | Crawled at `2.7 cm/s` & `2.9 deg/s`, triggered `Failed to make progress` 5x in 105 s and aborted; bogus 180 deg spin attempts on reverse starts; rear corner trapped permanently | **Fixed-point deadlock**: `v_ss = 0.4(v_ss + 0.04) => 0.0267 m/s` when `/odom` slew clamping interacted with `0.4x` slowdown. `RotationShimController` ignored reverse path tangents. | Clamp slew against internal `last_cmd_`; replace `RotationShimController` with direction-aware alignment in `LqrControllerCore`; absorb `< 0.08 m` micro-reversals. |
| **v1** | `last_cmd_` slew, `Q=(28, 5), R=0.6`, `max_lateral_accel=0.60`, no prediction, `icp_odom` frozen plan, `FootprintApproach 0.6s` | Completed 13.4 s goal with zero deadlocks, but weaved violently (`e_y = +/-27 cm`, `e_theta = +/-47 deg`, 4 steering reversals); single-tick `-178 deg` heading spike at absorbed reversal | **400 ms total loop lag** destabilized aggressive `Q=(28,5), R=0.6`; double angular slew clamping (`lqr_core` + `velocity_smoother`); full `0.50 m/s` entry into `R=0.30 m` turns starved feedback headroom; freezing path in `icp_odom` accumulated `22.0 cm` drift vs `map`; absorbed jitter waypoint kept backwards chord. | Add `prediction_horizon_s=0.25`, `curvature_preview_dist=0.45`, `curvature_wz_fraction=0.65`, `max_lateral_accel=0.30`, `Q=(10, 4), R=1.0`; disable internal angular slew; track directly in `map`; drop absorbed jitter waypoints + wide-chord tangents. |
| **v2** | Prediction + preview + `map`-frame tracking + `Q=(10, 4), R=1.0`, still using `nav2_collision_monitor` (`FootprintApproach 0.6s`) | Tight `R=0.31 m` initial turn tracked within **`0.4–1.8 cm`** (`e_theta = 2.3 deg`), zero weaving, zero frame drift; drifted `-23 cm` at a sharp S-curve inflection into a front-right obstacle, then **froze for 140 s** even during reverse recovery | (1) At S-curve inflection ($\kappa: -2.8 \to +1.35$), vehicle accelerated to `0.46 m/s` while `w_odom` lagged `-0.65 rad/s` behind `w_cmd = +1.0`. (2) Nav2's `FootprintApproach` checks `t = 0.0` *first* and sits downstream of `behavior_server`, blocking even safe reverse LQR, `EscapeObstacle`, and `BackUp`. | Add `yaw_rate_lag_threshold=0.35` to hold speed down across S-curve yaw reversals; disable `collision_monitor` for LQR (matching `rpp`/`mppi`); add **directional `local_costmap` forward-rollout** in `LqrController` that blocks entry into collision while allowing escape motions. |
| **v3** | Full v2 improvements + `yaw_rate_lag_threshold=0.35` + directional `local_costmap` binary collision check (`0.50 s` horizon, escape-safe) | **Full round-trip succeeded cleanly**: zero weaving, zero deadlocks, clean multi-cusp Reeds-Shepp reverse departures & parking, automatic tight-corner pause + 1 s replan | Tracking error reduced to `1–6 cm`; remaining isolated `10–20 cm` peaks came purely from single-tick `rtabmap` loop-closure jumps, which LQR recovered cleanly without oscillating; binary `0.50 s` check still issued abrupt `NoValidControl` halts near tight doorways. | Replace binary `NoValidControl` halt with **4-stage dynamic speed regulation** (`e11f593`, then `8485922`). |
| **v4** | Quadratic dynamic speed regulation (`8485922`: `obstacle_probe_horizon_s: 0.55`, `braking_lag_time_s: 0.20`, `obstacle_stop_grace_s: 1.2`) | Unnecessary `hold_stop` events dropped from **`76%` (initial `e11f593` `v_nom`-coupled prototype) to `17.7%`**; smooth deceleration before obstacles | Remaining `260–370 ms` MCU inner-loop lag still limited phase margin; constant-$R$ DARE amplified low-speed startup/creep steering feedback (`w_fb_rms` `1.96x` higher at low speed). | Tighten C50C MCU inner loop (Stage-A); retune `prediction_horizon_s: 0.15` & `braking_lag_time_s: 0.12` (`d918ed2`); add spatial-domain `gain_schedule_ref_speed: 0.25` (`b73738b`). |
| **v5** *(current default)* | Tuned C50C MCU inner loop (`53.5 / 25.7 ms`, $L=0$) + `prediction_horizon_s: 0.15` + `braking_lag_time_s: 0.12` + `gain_schedule_ref_speed: 0.25` | **`34.45 s` round-trip** (`4.34–5.37 cm` cruise $e_y$), `-46%` low-speed `w_fb_rms`, `0` grace timeouts on clean legs (clean G2: `0` aborts/recoveries), smooth `0.80 m/s^2` resume after transient ghost obstacle | Solved and validated as `controller:=lqr` default. | — |

### 2.3 Quantitative Hardware Benchmark (v3 Round-Trip Baseline)

Measured live on Wheeltec 4WD-Diff C50C + Raspberry Pi 5 (`localization:=rtabmap`, `controller:=lqr`):

| Metric | v1 (pre-tuning) | v3 Leg 0 (1.47 m straight) | v3 Leg 2 (5.44 m outbound curve) | v3 Leg 3 (8.01 m Reeds-Shepp return, 2 cusps) |
|---|---|---|---|---|
| **Outcome** | Succeeded (heavy weave) | **Succeeded** | **Succeeded (12.87 s)** | **Succeeded (26.07 s)** |
| **Cross-track error $e_y$ RMS** | `16.4 cm` (peak `+/-27 cm`) | **`2.39 cm`** | **`6.56 cm`** *(1–4 cm cruise; 1x 10.6 cm RTAB-Map snap)* | **`5.8 cm` cruise** *(0.1–4.9 cm reverse arc; survived 20.1 cm RTAB-Map snap)* |
| **Heading error $e_\theta$ RMS** | `24.1 deg` (peak `+/-47 deg`) | **`1.7 deg`** | **`6.0 deg`** (-75% vs v1) | **`5.4 deg` cruise** |
| **Mid-path steering sign flips** | `4` (limit cycle) | **`0`** | **`0`** | **`0`** (clean cusp transitions) |
| **Collision / deadlock events** | `0` (oscillated near walls) | **`0`** | **`0`** | **`0`** (1x clean 0.3 s corner hold -> 1 s replan -> reverse park within `1.4–5.1 cm`) |
| **SITL Seam C reference (`test_sitl_lqr.py`)** | — | Forward: **`10.0 mm` RMS** | 180 deg Reeds-Shepp turnaround: **`15.1 mm` RMS** | Costmap obstacle halt: **`336.8 ms`** (4/4 pass) |

> [!TIP]
> **Design lesson — do not mask controller lag by inflating vehicle limits**: Raising `acc_lim_theta` from `1.5` to `3.0 rad/s^2` was explicitly rejected. Vehicle profiles represent physical chassis and MCU boundaries (`MOT_OUT_MAX`), not controller tuning knobs; fixing phase lag (`prediction_horizon_s`), double slew clamping (`enable_angular_slew_limit: false`), and corner entry headroom achieved `1–6 cm` tracking without stressing the drivetrain or affecting `rpp`/`mppi`.

---

## 3. Tuning Rationale by Controller (Stage-A Hardware)

### 3.1 RPP (`controller:=rpp`, [`rpp.yaml`](../../bridge/vehkernel_bringup/params/controllers/rpp.yaml))

- **Disabled cost-regulated linear scaling**: `use_cost_regulated_linear_velocity_scaling` is `false` because it is a no-op on the uninflated binary (`0/254`) polygon `local_costmap`.
- **Lookahead tightening gated on MCU tuning**: Tightening `lookahead_time` from `1.5` to `1.15` (and `min_lookahead_dist` from `0.35` to `0.28`) was gated on Stage-A C50C MCU tuning ([C50C Inner-Loop Stage-A Report](c50c-inner-loop-stage-a.md)). On the untuned `371 ms` inner loop, reducing `lookahead_time` degraded phase margin (`28.7 deg`); after Stage-A (`25.7 ms` `cmd_vel -> odom`, `147.1 ms` `cmd_vel_nav -> odom`), `lookahead_time: 1.15` achieves **`47.4 deg` phase margin**.
- **Structural Reeds-Shepp turnaround weakness**: In Nav2 RPP, `allow_reversing: true` is mutually exclusive with `use_rotate_to_heading: true`. When `SmacPlannerHybrid` plans tight reverse/turnaround cusps in narrow corridors, RPP cannot rotate in place before departing, accumulating large heading errors (`45.73 deg` moving RMS) and triggering progress-checker recoveries.

### 3.2 MPPI (`controller:=mppi`, [`mppi.yaml`](../../bridge/vehkernel_bringup/params/controllers/mppi.yaml))

`MPPIController` samples `600` trajectories at `10.0 Hz` (`model_dt: 0.1 s`, `time_steps: 25`) on Raspberry Pi 5 ARM64.

- **Sampling & critic tuning without Pi 5 CPU overruns**: Tightening `vx_std: 0.20 -> 0.10` and `wz_std: 0.35 -> 0.20`, raising `temperature: 0.3 -> 0.55`, and setting `CostCritic.trajectory_point_step: 2 -> 1` (preventing 2.5 cm costmap cells from being skipped between checks) improved path alignment and smoothness while holding `10.0 Hz` with **`0` missed cycles** (`p95 = 102.8 ms`).
- **Circumscribed inflation radius fix (`3445148`)**: Raising `local_costmap.inflation_layer.inflation_radius` from `0.60` to `0.65`—strictly above the vehicle's `0.623 m` padded circumscribed radius—eliminated **`622 -> 0` `[computeCircumscribedCost]` errors** and reduced moving cross-track error $e_y$ by **`-24.5%`** (`8.27 -> 6.24 cm`).

### 3.3 LQR (`controller:=lqr`, [`lqr.yaml`](../../bridge/vehkernel_bringup/params/controllers/lqr.yaml))

- **v3 -> v4 (quadratic dynamic speed regulation)**: Replaced binary `0.50 s` `NoValidControl` with 4-stage regulation (`8485922` cut `hold_stop` from `76%` in `e11f593` down to `17.7%`).
- **v4 -> v5 (post-MCU tightening, `d918ed2`)**: Tightened `prediction_horizon_s` (`0.20 -> 0.15 s`) and `braking_lag_time_s` (`0.20 -> 0.12 s`), achieving **`0` grace timeouts**.
- **Spatial-domain `gain_schedule_ref_speed` ablation (`3445148`, `b73738b`)**:
  - `v_ref = 0.0` (`d918ed2`): Fast (`33.16 s`) and accurate (`4.90 cm` moving $e_y$), but high low-speed steering chatter (`21` reversals, `3` patience exceeded, `w_fb_rms = 0.376` vs `0.192` cruise).
  - `v_ref = 0.50` (`3445148`): Cut low-speed `w_fb_rms` to `0.204` (`0.83x`), but softened `0.25–0.35 m/s` cornering stiffness, causing empty-corridor stalls in Run 1 and higher moving $e_y$ (`7.61 cm`).
  - **`v_ref = 0.25` (`b73738b`, final default)**: Preserves full cornering/cruise stiffness above `0.25 m/s` while tapering low-speed startup/creep gains, capturing the **sweet spot**: `-46%` lower low-speed `w_fb_rms` (`0.204`), lowest command/odom angular rate variation, fewest LQR reversals (`16`), and `4.34–5.37 cm` cruise $e_y$.

---

## 4. Hardware A/B/C Benchmark

All runs were executed on the **same Stage-A tuned Wheeltec 4WD-Diff C50C V1.1 + Raspberry Pi 5** (`localization:=rtabmap`, testbed profile override) over an **indoor ~90 cm narrow-corridor round-trip (~5.6 m outbound + ~5.6 m return)**. Errors are measured from `/tf` (`map -> base_link`) against `/plan`.

| Controller / variant | Commit | Total round-trip time | Outbound + return | Moving $e_y$ RMS (peak) | Cruise $e_y$ RMS | Moving / cruise $e_\theta$ RMS | Avg speed | Reversals | Faults / recoveries |
|---|---|---|---|---|---|---|---|---|---|
| **`rpp`** | `d918ed2` | `82.09 s` | `18.36 + 63.73 s` | `7.52 cm` (`41.69 cm`) | — | `45.73 deg` mov | `0.228 m/s` | — | `4` progress fails, `3` recoveries |
| **`mppi`** | `3445148` | `65.50 s` | `31.10 + 34.40 s` | `6.24 cm` (`13.67 cm`) | `5.67 cm` | `7.54 deg` cru | `0.179 m/s` | `6` | `0` errors, `0` CPU overruns, `0` recoveries; `/cmd_vel_nav` ang accel `0.18 rad/s^2` |
| **`lqr` (`v_ref=0.0`)** | `d918ed2` | `33.16 s` | `14.57 + 18.59 s` | `4.90 cm` | `4.69 cm` | — | — | `21` | `3` patience exceeded, `0` grace timeouts; low-speed `w_fb_rms = 0.376` (`1.96x` cruise `0.192`) |
| **`lqr` (`v_ref=0.50`)** | `3445148` | `37.22 s` (R2) | — | `7.61 cm` | — | — | — | — | Empty-corridor stalls in R1 (softened `0.25–0.35 m/s` cornering); low-speed `w_fb_rms = 0.204` (`0.83x`) |
| **`lqr` (`v_ref=0.25`, default)** | `b73738b` | **`34.45 s`** *(excl. 10.39 s ghost hold)* | Clean return G2: **`16.35 s`** | — | `5.12–5.37 cm` (G2: **`4.34 cm`**) | — | — | **`16`** | `1` patience exceeded (`0` on G2); low-speed `w_fb_rms = 0.204` (`-46%`), lowest `dw_cmd` (`0.92`) & `dw_odom` (`1.79`) |

### Key Benchmark Observations

1. **`lqr` (`v_ref=0.25`) is 1.9x faster than `mppi` and 2.4x faster than `rpp`** (`34.45 s` vs `65.50 s` vs `82.09 s`) while achieving the tightest cruise cross-track accuracy (`4.34–5.37 cm`).
2. **Dynamic obstacle regulation verified live**: During `lqr` (`v_ref=0.25`) run G1, a transient `local_costmap` ghost obstacle triggered smooth deceleration (`-0.25 -> 0.00 m/s`) followed by a clean `0.80 m/s^2` resume once cleared.
3. **`mppi` provides ultra-smooth angular commands in clutter**: With `inflation_radius: 0.65`, `mppi` completed the round-trip with `0` recoveries, `0` errors, and `0.18 rad/s^2` `/cmd_vel_nav` angular acceleration, trading speed (`0.179 m/s`) and Pi 5 CPU headroom for local trajectory deformation.
4. **`rpp` struggles on tight Reeds-Shepp reversals**: Without in-place heading alignment when `allow_reversing: true`, RPP's return leg slowed to `63.73 s` with `4` progress-checker failures.

---

## 5. Practical Decision Matrix

| Use case | Recommended controller | Why |
|---|---|---|
| **Precision tracking, narrow corridors, Reeds-Shepp cusps, repeatable benchmarking** | **`controller:=lqr`** *(recommended)* | Fastest round-trip (`34.45 s`), lowest cruise $e_y$ (`4.34–5.37 cm`), native reverse alignment, deterministic FOPDT-matched poles, minimal Raspberry Pi 5 CPU load. |
| **Dynamic clutter requiring local path deformation around unmapped obstacles** | **`controller:=mppi`** | Jointly optimizes obstacle repulsion and path following across 600 sampled rollouts (`0` recoveries, smooth `0.18 rad/s^2` angular commands). Requires `inflation_radius >` circumscribed radius and sufficient Pi 5 CPU margin at `10 Hz`. |
| **Simple open-space baseline with minimal tuning** | **`controller:=rpp`** | Lightweight geometric baseline suitable for wide spaces without tight Reeds-Shepp turnarounds. |

---

## 6. Future Optimization Roadmap

| Optimization candidate | Control-theory mechanism | Expected gain | Trade-offs / prerequisites |
|---|---|---|---|
| **1. 3-State Augmented LQR + Smith Predictor + Inverse-Pole Feedforward** | Augment state to $x = [e_y,\, e_\theta,\, e_\omega]^T$; add dead-time Smith predictor and derivative feedforward $\omega_{\text{ff}} = \omega_{\text{ref}} + \tau_\omega \dot{\omega}_{\text{ref}}$ | **-20% to -24% S-curve RMS** on pre-Stage-A FOPDT (`1.27 -> 0.97 cm` at `0.50 m/s`) | Requires per-vehicle $\tau_\omega$ identification and careful `d(kappa)/ds` smoothing. |
| **2. Higher cruise speed (`0.70–0.80 m/s`) + speed-adaptive collision horizon** | Raise straightaway `max_vel_x` while scaling collision horizon to $\max(0.50,\; \|v\|/\|a_{x,\min}\| + t_{\text{lag}})$ | **-22% straight settling time** (`3.85 -> 3.00 s`) | Requires MCU `MOT_OUT_MAX` headroom and dynamic `collision_check_horizon_s` scaling. |
| **3. Tighten C50C MCU inner velocity loop — Completed (Stage-A)** | Tune firmware wheel-speed / gyro yaw-rate PI bandwidth ([Spec 0009](../specs/0009-body-velocity-control.md), [C50C Stage-A Report](c50c-inner-loop-stage-a.md)) | Reduced `cmd_vel -> odom` lag from `334/371 ms` to `53.5 / 25.7 ms`, $L=0$ | Completed and live on C50C. |
| **4. Smooth `rtabmap` loop-closure jumps (`map -> icp_odom`)** | Low-pass or bounded-slew filter on `map -> icp_odom` pose corrections | Eliminates **~80% of real-world peak $e_y$ excursions** (single-tick `10–20 cm` SLAM snaps) | Must preserve prompt convergence in tight doorways. |
