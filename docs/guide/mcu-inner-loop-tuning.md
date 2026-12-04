# MCU inner-loop latency diagnosis and velocity/yaw-rate tuning

Tightening the MCU inner Control Chain ([ADR-0013](../adr/0013-control-chain-and-vehicle-models.md), [Spec 0009](../specs/0009-body-velocity-control.md)) is the highest-leverage multiplier across all upper-layer Nav2 path controllers (`rpp`, `mppi`, `lqr`) as well as standalone driving. From the companion computer's perspective, the MCU's wheel-speed and gyroscope yaw-rate loops form the inner actuator plant: any dead time $L$ or first-order time constant $\tau$ at this layer directly erodes outer-loop phase margin and forces conservative lookahead, slow cornering, or limit-cycle weaving.

This guide documents the root-cause latency diagnosis on the Wheeltec 4WD-Diff **C50C V1.1** board, the step-by-step safe tuning procedure via `/bridge` parameters, and the Stage-A hardware results. For how these inner-loop gains translate into Nav2 controller tuning and round-trip tracking performance, see the [Nav2 controller comparison and benchmark guide](controller-comparison.md).

---

## 1. Root-cause breakdown on C50C V1.1

During initial Nav2 bring-up on the Wheeltec 4WD-Diff C50C V1.1 (`max_vel_x = 0.50 m/s`, `max_vel_theta = 1.0 rad/s`, `acc_lim_x = 0.8 m/s²`, `acc_lim_theta = 1.5 rad/s²`), closed-loop telemetry showed `260–370 ms` of inner-loop velocity/yaw-rate lag. A systematic hardware and firmware audit isolated the actual cause:

1. **Peripheral bus ruled out (`400 kHz` I2C)**: The C50C V1.1 uses software bit-banged I2C (`PB9=SCL`, `PB8=SDA` pin swap) at `400 kHz` and `200 Hz` IMU polling. At `10×` the `20 Hz` Nav2 control rate—with only `~3 ms` IMU digital low-pass filter (DLPF) delay and `0 ms` Estimator/encoder filter lag—the sensor bus was **not** the `260–370 ms` bottleneck.
2. **Firmware pipeline fixes drove dead time $L$ to `0.0 ms`**: Three targeted firmware updates eliminated transport and scheduling dead time:
   - `6933c1e`: Estimator-before-control-chain ordering on `wq:ctrl`, eliminating `5 ms` of stale gyroscope data per tick.
   - `841bf98`: Smooth `MOT_DEADZONE` stiction feedforward to break static friction without step discontinuities.
   - `b6e9452`: `500 Hz` Link transport paired with a `100 Hz` `/odom` stream.
   Together, these fixes reduced measured `cmd_vel -> odom` dead time $L$ from `40–80 ms` down to **`0.0 ms`**.
3. **Slew and output caps were already uncapped**: Inspecting live `/bridge` parameters confirmed `MOT_SLEWRATE=80.0`, `MOT_OUT_MAX=0.8`, `VEL_ACC_MAX=16.0`, and `VEL_DEC_MAX=16.0` were not throttling acceleration.
4. **True $\tau$ culprits isolated**: With $L = 0.0\text{ ms}$ and no slew clamping, the remaining `333.7 ms` linear and `371.1 ms` angular time constants came strictly from conservative stock PI and feedforward gains:
   - `MOT_SPD_FF = 0.02` (too small, forcing the integrator to wind up for steady-state speed)
   - `MOT_DEADZONE = 0.0` (leaving tire/gearbox stiction uncompensated)
   - `MOT_SPD_P = 0.01`, `MOT_SPD_I = 0.05` (low wheel-velocity bandwidth)
   - `RATE_YAW_P = 0.5`, `RATE_YAW_I = 1.0` (low yaw-rate bandwidth)

---

## 2. Safe tuning procedure

All MCU parameters are exposed at runtime through the [ROS2 Bridge](ros2-bridge.md) (`/bridge`) and automatically persisted to Flash when updated via `ros2 param set`.

### 2.1 Environment setup

In a non-interactive shell or SSH session on the companion computer, export the Bridge environment (DDS domain, `CYCLONEDDS_URI`, and `RMW_IMPLEMENTATION`) before calling `ros2 param`:

```bash
set -a && source ~/.config/vehkernel/bridge.env && set +a
```

### 2.2 Tuning order

Tune from the inside out so each loop stabilizes on a well-behaved inner stage:

1. **Stiction deadzone and velocity feedforward (`MOT_DEADZONE`, `MOT_SPD_FF`)**:
   - Set `MOT_DEADZONE` just high enough to overcome static drivetrain friction on smooth ramp-in (`0.03` on C50C 4WD-Diff) without causing zero-speed motor hum.
   - Adjust `MOT_SPD_FF` so open-loop steady-state DC gain $K$ sits near `1.00` before relying on `MOT_SPD_I`.
2. **Wheel velocity PI (`MOT_SPD_P`, `MOT_SPD_I`)**:
   - Raise `MOT_SPD_P` and `MOT_SPD_I` incrementally while commanding linear velocity steps on `/cmd_vel`.
   - Monitor `/vehkernel/wheel_encoders` at rest (`v_cmd = 0, w_cmd = 0`): stop raising gains well before encoder quantization triggers zero-speed chatter.
3. **Gyroscope yaw-rate PI (`RATE_YAW_P`, `RATE_YAW_I`)**:
   - Once wheel loops track cleanly, raise `RATE_YAW_P` and `RATE_YAW_I` incrementally using angular velocity steps on `/cmd_vel`.

```bash
# Example: applying C50C Stage-A gains (auto-persisted to MCU Flash)
ros2 param set /bridge MOT_DEADZONE 0.03
ros2 param set /bridge MOT_SPD_FF 0.035
ros2 param set /bridge MOT_SPD_P 0.025
ros2 param set /bridge MOT_SPD_I 0.20
ros2 param set /bridge RATE_YAW_P 1.0
ros2 param set /bridge RATE_YAW_I 2.5
```

### 2.3 Separating `cmd_vel -> odom` vs. `cmd_vel_nav -> odom` FOPDT

When identifying First-Order Plus Dead-Time (FOPDT) dynamics $G(s) = \frac{K}{\tau s + 1} e^{-L s}$:

- **`cmd_vel -> odom`**: Send step inputs directly to `/cmd_vel` (bypassing Nav2's `velocity_smoother`). This isolates the true MCU + drivetrain plant ($\tau_{v_x}$, $\tau_{\omega_z}$, $L$).
- **`cmd_vel_nav -> odom`**: Send step inputs through `/cmd_vel_nav` (upstream of `velocity_smoother`). This measures the effective lag seen by Nav2 path controllers (`rpp`, `mppi`, `lqr`), which includes the smoother's `acc_lim_x` / `acc_lim_theta` ramp.

### 2.4 Verification checks

After each parameter step, verify:

1. **Zero-speed encoder stability**: Standard deviation on `/vehkernel/wheel_encoders` at rest remains low (`0.013–0.016 rad/s` on C50C) with zero hunting or audible chatter.
2. **Kinematic correlation**: Pearson correlation $r$ between wheel-derived body velocity and `/odom` twist remains near unity ($r \approx 0.998$).
3. **Steady-state accuracy**: DC gain $K \in [0.98, 1.02]$ and steady-state linear velocity error within a few mm/s.

---

## 3. C50C Stage-A quantitative results

Applying the Stage-A parameters on C50C V1.1 produced the following FOPDT and health measurements:

### Parameter changes

| Parameter | Stock default | Stage-A tuned | Role |
|---|---|---|---|
| `MOT_DEADZONE` | `0.0` | `0.03` | Smooth stiction feedforward |
| `MOT_SPD_FF` | `0.02` | `0.035` | Wheel velocity feedforward |
| `MOT_SPD_P` | `0.01` | `0.025` | Wheel velocity proportional gain |
| `MOT_SPD_I` | `0.05` | `0.20` | Wheel velocity integral gain |
| `RATE_YAW_P` | `0.5` | `1.0` | Gyroscope yaw-rate proportional gain |
| `RATE_YAW_I` | `1.0` | `2.5` | Gyroscope yaw-rate integral gain |

### Measured plant improvement

| Metric | Stock baseline | Stage-A tuned | Improvement / notes |
|---|---|---|---|
| `cmd_vel -> odom` $\tau_{v_x}$ | `333.7 ms` | **`53.5 ms`** | **6.2× faster** ($K = 1.015$, $R^2 = 0.9936$, steady-state error `+0.0005 m/s`) |
| `cmd_vel -> odom` $\tau_{\omega_z}$ | `371.1 ms` | **`25.7 ms`** | **14.4× faster** ($K = 1.014$, $R^2 = 0.9904$) |
| `cmd_vel -> odom` dead time $L$ | `40–80 ms` | **`0.0 ms`** | Eliminated by `wq:ctrl` ordering + `500 Hz` Link |
| `cmd_vel_nav -> odom` $\tau_{\omega_z}$ | `636.1 ms` | **`147.1 ms`** | **4.3× faster** (includes `velocity_smoother`) |
| Zero-speed `/vehkernel/wheel_encoders` std | — | `0.013–0.016 rad/s` | Zero chatter or hunting at rest |
| Wheel-to-`/odom` correlation $r$ | — | **`0.998`** | Clean kinematic coupling |

### Why Stage B was intentionally skipped

A more aggressive Stage-B MCU tuning pass was **intentionally skipped**:

- At $\tau_{v_x} = 53.5\text{ ms}$ and $\tau_{\omega_z} = 25.7\text{ ms}$, the MCU inner loop already settles in **less than one `20 Hz` Nav2 control tick (`50 ms`)**.
- The remaining `147.1 ms` in `cmd_vel_nav -> odom` originates in Nav2's `velocity_smoother` (`acc_lim_theta = 1.5 rad/s²`), not the MCU. Raising MCU gains further would yield negligible outer-loop tracking improvement while reducing noise margin against gearbox backlash and encoder quantization.

---

## 4. Downstream impact on Nav2 controllers

Once the C50C inner loop was tightened, upper-layer controller presets were updated in [`d918ed2`](../../bridge/vehkernel_bringup/params/controllers/lqr.yaml) to take advantage of the additional phase margin without modifying physical vehicle limits (`wheeltec-4wd-diff.toml`):

- **`rpp` (`rpp.yaml`)**: Tightening the MCU inner loop raised phase margin at `lookahead_time = 1.15` from `28.7°` (unsafe on the untuned `260 ms` plant) to **`47.4°`**, unlocking `lookahead_time: 1.5 -> 1.15` and `min_lookahead_dist: 0.35 -> 0.28`.
- **`lqr` (`lqr.yaml`)**: `prediction_horizon_s: 0.20 -> 0.15`, `braking_lag_time_s: 0.20 -> 0.12`.

See the [Nav2 controller comparison and benchmark guide](controller-comparison.md) for the side-by-side hardware benchmark across `rpp`, `mppi`, and `lqr`.
