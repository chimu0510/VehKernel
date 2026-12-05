# C50C V1.1 inner-loop Stage-A latency report

This report documents the root-cause latency investigation and Stage-A inner-loop tuning results on the Wheeltec 4WD-Diff **C50C V1.1** board ([board reference](../boards/c50c-v1_1.md)). For the reusable operator tuning procedure, see [MCU inner-loop tuning](../operations/mcu-inner-loop-tuning.md); for the downstream Nav2 controller benchmark, see [Controller benchmark](controller-benchmark.md).

---

## 1. Root-cause breakdown on C50C V1.1

During initial Nav2 bring-up on the Wheeltec 4WD-Diff C50C V1.1 (`max_vel_x = 0.50 m/s`, `max_vel_theta = 1.0 rad/s`, `acc_lim_x = 0.8 m/s²`, `acc_lim_theta = 1.5 rad/s²`), closed-loop telemetry showed `260–370 ms` of inner-loop velocity/yaw-rate lag. A systematic hardware and firmware audit isolated the actual cause:

1. **Peripheral bus ruled out (`400 kHz` I2C):** The C50C V1.1 uses software bit-banged I2C (`PB9=SCL`, `PB8=SDA` pin swap) at `400 kHz` and `200 Hz` IMU polling. At `10×` the `20 Hz` Nav2 control rate—with only `~3 ms` IMU digital low-pass filter (DLPF) delay and `0 ms` Estimator/encoder filter lag—the sensor bus was **not** the `260–370 ms` bottleneck.
2. **Firmware pipeline fixes drove dead time $L$ to `0.0 ms`:** Three targeted firmware updates eliminated transport and scheduling dead time:
   - `6933c1e`: Estimator-before-control-chain ordering on `wq:ctrl`, eliminating `5 ms` of stale gyroscope data per tick.
   - `841bf98`: Smooth `MOT_DEADZONE` stiction feedforward to break static friction without step discontinuities.
   - `b6e9452`: `500 Hz` Link transport paired with a `100 Hz` `/odom` stream.
   Together, these fixes reduced measured `cmd_vel -> odom` dead time $L$ from `40–80 ms` down to **`0.0 ms`**.
3. **Slew and output caps were already uncapped on the live bench:** Inspecting live `/bridge` parameters confirmed that the vehicle-specific raised overrides (`MOT_SLEWRATE=80.0`, `MOT_OUT_MAX=0.8`, `VEL_ACC_MAX=16.0`, and `VEL_DEC_MAX=16.0`, raised above the firmware stock defaults of `2.0`, `0.3`, `1.0`, and `1.0`) were not throttling acceleration.
4. **True $\tau$ culprits isolated:** With $L = 0.0\text{ ms}$ and no slew clamping, the remaining `333.7 ms` linear and `371.1 ms` angular time constants came strictly from conservative stock PI and feedforward gains:
   - `MOT_SPD_FF = 0.02` (too small, forcing the integrator to wind up for steady-state speed)
   - `MOT_DEADZONE = 0.0` (leaving tire/gearbox stiction uncompensated)
   - `MOT_SPD_P = 0.01`, `MOT_SPD_I = 0.05` (low wheel-velocity bandwidth)
   - `RATE_YAW_P = 0.5`, `RATE_YAW_I = 1.0` (low yaw-rate bandwidth)

---

## 2. Stage-A quantitative results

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

## 3. Downstream impact on Nav2 controllers

Once the C50C inner loop was tightened, upper-layer controller presets were updated in [`d918ed2`](../../bridge/vehkernel_bringup/params/controllers/lqr.yaml) to take advantage of the additional phase margin without modifying physical vehicle limits (`wheeltec-4wd-diff.toml`):

- **`rpp` (`rpp.yaml`):** Tightening the MCU inner loop raised phase margin at `lookahead_time = 1.15` from `28.7°` (unsafe on the untuned `260 ms` plant) to **`47.4°`**, unlocking `lookahead_time: 1.5 -> 1.15` and `min_lookahead_dist: 0.35 -> 0.28`.
- **`lqr` (`lqr.yaml`):** `prediction_horizon_s: 0.20 -> 0.15`, `braking_lag_time_s: 0.20 -> 0.12`.

See [Controller benchmark](controller-benchmark.md) for the side-by-side hardware benchmark across `rpp`, `mppi`, and `lqr`.
