# Nav2 controller comparison, tuning rationale, and hardware benchmark

Vehkernel's navigation stack provides three launch-selectable Nav2 path controllers (`controller:=rpp|mppi|lqr`) under a shared planner, costmap, and recovery architecture ([ADR-0029](../adr/0029-vehicle-profile-and-pluggable-navigation.md), [Autonomous navigation](navigation.md)). This guide documents the architectural positioning, controller-specific tuning rationale, and apples-to-apples real-hardware benchmark on the Stage-A tuned Wheeltec 4WD-Diff **C50C V1.1** ([MCU inner-loop tuning guide](mcu-inner-loop-tuning.md)).

---

## 1. Shared navigation architecture

All three controllers sit downstream of the same global planner and safety behaviors on the companion computer:

- **Global planner**: `SmacPlannerHybrid` (`REEDS_SHEPP` motion model) generates oriented, collision-free forward and reverse paths with cusps.
- **Local costmap**: `local_costmap.inflation_layer.enabled` is **`false` for all three controllers** (`rpp`, `mppi`, `lqr`) on asymmetric polygon footprints (`mppi` only adds `footprint_padding: 0.025`). Raising `nav2_base.yaml`'s `inflation_radius: 0.60 -> 0.65` (> `0.623 m` padded circumscribed radius) satisfies Nav2's `computeCircumscribedCost` validation queried by MPPI's `CostCritic`.
- **Global costmap**: 2D costmap without `voxel_layer`, keeping global replanning lightweight on Raspberry Pi 5.
- **Recovery & collision monitor**: `nav2_collision_monitor` remains disabled across all three controllers so `EscapeObstacle` and reverse Reeds-Shepp segments are never locked out at $t = 0$.

---

## 2. Tuning rationale by controller

### 2.1 RPP (`controller:=rpp`, `rpp.yaml`)

`RegulatedPurePursuitController` computes a single geometric lookahead arc ($\kappa = 2 y_l / L^2$) with velocity-scaled lookahead distance.

- **Disabled cost-regulated linear scaling**: `use_cost_regulated_linear_velocity_scaling` is set to `false` because it is a no-op on the uninflated binary (`0/254`) polygon `local_costmap`.
- **Lookahead tightening gated on MCU tuning**: Tightening `lookahead_time` from `1.5` to `1.15` (and `min_lookahead_dist` from `0.35` to `0.28`) was intentionally **gated on C50C MCU inner-loop tuning** ([MCU inner-loop tuning guide](mcu-inner-loop-tuning.md)). On the untuned `371 ms` inner loop, reducing `lookahead_time` degraded phase margin (`28.7°`); after Stage-A MCU tuning (`25.7 ms` `cmd_vel -> odom`, `147.1 ms` `cmd_vel_nav -> odom`), `lookahead_time: 1.15` achieves **`47.4°` phase margin**.
- **Structural Reeds-Shepp turnaround weakness**: In Nav2 RPP, `allow_reversing: true` is mutually exclusive with `use_rotate_to_heading: true`. When `SmacPlannerHybrid` plans tight reverse/turnaround cusps in narrow corridors, RPP cannot rotate in place before departing, accumulating large heading errors (`45.73°` moving RMS) and triggering progress-checker recoveries.

### 2.2 MPPI (`controller:=mppi`, `mppi.yaml`)

`MPPIController` samples `600` trajectories at `10.0 Hz` (`model_dt: 0.1 s`, `time_steps: 25`) on Raspberry Pi 5 ARM64.

- **Sampling & critic tuning without Pi 5 CPU overruns**: Tightening `vx_std: 0.20 -> 0.10` and `wz_std: 0.35 -> 0.20`, raising `temperature: 0.3 -> 0.55`, and setting `CostCritic.trajectory_point_step: 2 -> 1` (preventing 2.5 cm costmap cells from being skipped between checks) improved path alignment and smoothness while holding `10.0 Hz` with **`0` missed cycles** (`p95 = 102.8 ms`).
- **Circumscribed inflation radius fix (`3445148`)**: Raising `local_costmap.inflation_layer.inflation_radius` from `0.60` to `0.65`—strictly above the vehicle's `0.623 m` padded circumscribed radius—eliminated **`622 -> 0` `[computeCircumscribedCost]` errors** and reduced moving cross-track error $e_y$ by **`-24.5%`** (`8.27 -> 6.24 cm`).

### 2.3 LQR (`controller:=lqr`, `lqr.yaml`)

`vehkernel_lqr_controller::LqrController` runs a deterministic 20 Hz gain-scheduled discrete-time Frenet LQR with curvature feedforward and built-in direction-aware in-place alignment ([LQR path controller guide](lqr-controller.md)).

- **v3 → v4 (quadratic dynamic speed regulation)**: Replaced v3's binary `0.50 s` `NoValidControl` check with 4-stage escape-safe dynamic speed regulation. An initial v4 prototype (`e11f593`) suffered a `v_nom`-coupled braking margin deadlock that triggered `76%` `hold_stop`; `8485922` introduced the exact quadratic braking law (`braking_lag_time_s`, `braking_cell_margin_m`), speed-aware forward-arc probe, and curvature-preserving `hold_stop`, cutting `hold_stop` from **`76%` down to `17.7%`**.
- **v4 → v5 (post-MCU tightening, `d918ed2`)**: With MCU inner-loop lag reduced to `53.5 / 25.7 ms`, `prediction_horizon_s` was tightened from `0.20 -> 0.15 s` and `braking_lag_time_s` from `0.20 -> 0.12 s`, achieving **`0` grace timeouts**.
- **Spatial-domain speed-scaled gain scheduling (`3445148`, `b73738b`)**: Standard constant-$R$ DARE (`gain_schedule_ref_speed: 0.0`) over-amplifies steering feedback at low speeds (`w_fb_rms` `0.376` at low speed vs `0.192` at cruise, a `1.96×` jump). Scaling steering effort as $R_{\text{eff}}(|v|) = r_\omega (\max(|v|, v_{\text{ref}}) / |v|)^2$ keeps spatial stiffness $k_y/|v|$ constant below $v_{\text{ref}}$:
  - `v_ref = 0.0` (`d918ed2`): Fast (`33.16 s`) and accurate (`4.90 cm` moving $e_y$), but high low-speed steering chatter (`21` reversals, `3` patience exceeded).
  - `v_ref = 0.50` (`3445148`): Cut low-speed `w_fb_rms` to `0.204` (`0.83×`), but softened `0.25–0.35 m/s` cornering stiffness, causing empty-corridor stalls in Run 1 and higher moving $e_y$ (`7.61 cm`).
  - **`v_ref = 0.25` (`b73738b`, final default)**: Preserves full cornering/cruise stiffness above `0.25 m/s` while tapering low-speed startup/creep gains, capturing the **sweet spot**: `-46%` lower low-speed `w_fb_rms` (`0.204`), lowest command/odom angular rate variation, fewest LQR reversals (`16`), and `4.34–5.37 cm` cruise $e_y$.

---

## 3. Hardware A/B/C benchmark

All runs were executed on the **same Stage-A tuned Wheeltec 4WD-Diff C50C V1.1 + Raspberry Pi 5** (`wheeltec-4wd-diff.toml` unchanged: `max_vel_x = 0.50 m/s`, `min_vel_x = -0.25 m/s`, `max_vel_theta = 1.0 rad/s`, `acc_lim_x = 0.8 m/s²`, `acc_lim_theta = 1.5 rad/s²`, `localization:=rtabmap`) over an **indoor laboratory ~90 cm narrow-corridor round-trip (~5.6 m outbound + ~5.6 m return)**. Cross-track ($e_y$) and heading ($e_\theta$) errors are measured from `/tf` (`map -> base_link`) against the active `/plan`.

| Controller / variant | Commit | Total round-trip time | Outbound + return | Moving $e_y$ RMS (peak) | Cruise $e_y$ RMS | Moving / cruise $e_\theta$ RMS | Avg speed | Reversals | Faults / recoveries |
|---|---|---|---|---|---|---|---|---|---|
| **`rpp`** | `d918ed2` | `82.09 s` | `18.36 + 63.73 s` | `7.52 cm` (`41.69 cm`) | — | `45.73°` mov | `0.228 m/s` | — | `4` progress fails, `3` recoveries |
| **`mppi`** | `3445148` | `65.50 s` | `31.10 + 34.40 s` | `6.24 cm` (`13.67 cm`) | `5.67 cm` | `7.54°` cru | `0.179 m/s` | `6` | `0` errors, `0` CPU overruns, `0` recoveries; `/cmd_vel_nav` ang accel `0.18 rad/s²` |
| **`lqr` (`v_ref=0.0`)** | `d918ed2` | `33.16 s` | `14.57 + 18.59 s` | `4.90 cm` | `4.69 cm` | — | — | `21` | `3` patience exceeded, `0` grace timeouts; low-speed `w_fb_rms = 0.376` (`1.96×` cruise `0.192`) |
| **`lqr` (`v_ref=0.50`)** | `3445148` | `37.22 s` (R2) | — | `7.61 cm` | — | — | — | — | Empty-corridor stalls in R1 (softened `0.25–0.35 m/s` cornering); low-speed `w_fb_rms = 0.204` (`0.83×`) |
| **`lqr` (`v_ref=0.25`, default)** | `b73738b` | **`34.45 s`** *(excl. 10.39 s ghost hold)* | Clean return G2: **`16.35 s`** | — | `5.12–5.37 cm` (G2: **`4.34 cm`**) | — | — | **`16`** | `1` patience exceeded (`0` on G2); low-speed `w_fb_rms = 0.204` (`-46%`), lowest `dw_cmd` (`0.92`) & `dw_odom` (`1.79`) |

### Key benchmark observations

1. **`lqr` (`v_ref=0.25`) is 1.9× faster than `mppi` and 2.4× faster than `rpp`** (`34.45 s` vs `65.50 s` vs `82.09 s`) while achieving the tightest cruise cross-track accuracy (`4.34–5.37 cm`).
2. **Dynamic obstacle regulation verified live**: During `lqr` (`v_ref=0.25`) run G1, a transient `local_costmap` ghost obstacle triggered textbook smooth deceleration (`-0.25 -> 0.00 m/s`) followed by a clean `0.80 m/s²` acceleration resume once the transient cleared.
3. **`mppi` provides ultra-smooth angular commands in clutter**: With `inflation_radius: 0.65`, `mppi` completed the round-trip with `0` recoveries, `0` errors, and `0.18 rad/s²` `/cmd_vel_nav` angular acceleration, trading speed (`0.179 m/s`) and companion CPU headroom for local trajectory deformation.
4. **`rpp` struggles on tight Reeds-Shepp reversals**: Without in-place heading alignment when `allow_reversing: true`, RPP's return leg slowed to `63.73 s` with `4` progress-checker failures.

---

## 4. Practical decision matrix

| Use case | Recommended controller | Why |
|---|---|---|
| **Precision tracking, narrow corridors, Reeds-Shepp cusps, repeatable benchmarking** | **`controller:=lqr`** *(recommended)* | Fastest round-trip (`34.45 s`), lowest cruise $e_y$ (`4.34–5.37 cm`), native reverse alignment, deterministic FOPDT-matched poles, minimal Raspberry Pi 5 CPU load. |
| **Dynamic clutter requiring local path deformation around unmapped obstacles** | **`controller:=mppi`** | Jointly optimizes obstacle repulsion and path following across 600 sampled rollouts (`0` recoveries, smooth `0.18 rad/s²` angular commands). Requires `inflation_radius >` circumscribed radius and sufficient Pi 5 CPU margin at `10 Hz`. |
| **Simple open-space baseline with minimal tuning** | **`controller:=rpp`** | Lightweight geometric baseline suitable for wide spaces without tight Reeds-Shepp turnarounds. |
