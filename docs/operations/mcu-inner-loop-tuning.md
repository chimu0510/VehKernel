# MCU inner-loop tuning

Tightening the MCU inner Control Chain ([ADR-0013](../adr/0013-control-chain-and-vehicle-models.md), [Spec 0009](../specs/0009-body-velocity-control.md)) is the highest-leverage multiplier across all upper-layer Nav2 path controllers (`rpp`, `mppi`, `lqr`) as well as standalone driving. From the companion computer's perspective, the MCU's wheel-speed and gyroscope yaw-rate loops form the inner actuator plant: any dead time $L$ or first-order time constant $\tau$ at this layer directly erodes outer-loop phase margin and forces conservative lookahead, slow cornering, or limit-cycle weaving.

This guide is the operator tuning procedure for any Vehkernel chassis via the [ROS2 Bridge](ros2-bridge.md) (`/bridge`). For the C50C V1.1 hardware latency investigation and Stage-A experimental benchmark, see [C50C V1.1 inner-loop Stage-A report](../reports/c50c-inner-loop-stage-a.md).

---

## 1. Stock firmware defaults vs. vehicle overrides

Before tuning PI gains, verify that output caps and slew limiters are not throttling the vehicle's acceleration. Firmware stock defaults are intentionally conservative for safe first bring-up:

| Parameter | Source | Stock default | Purpose |
|---|---|---|---|
| `MOT_OUT_MAX` | [`modules/actuators/params.toml`](../../modules/actuators/params.toml) | `0.3` | Maximum duty cycle (`0.0–1.0`); raised on tuned vehicles (for example `0.8` on C50C) |
| `MOT_SLEWRATE` | [`modules/actuators/params.toml`](../../modules/actuators/params.toml) | `2.0` 1/s | Maximum duty ramp rate per second (`0` disables); raised on tuned vehicles (for example `80.0`) |
| `VEL_ACC_MAX` | [`modules/control/velocity/params.toml`](../../modules/control/velocity/params.toml) | `1.0` m/s² | Body velocity ramp-up limit (`0` disables); raised on tuned vehicles (for example `16.0`) |
| `VEL_DEC_MAX` | [`modules/control/velocity/params.toml`](../../modules/control/velocity/params.toml) | `1.0` m/s² | Body velocity ramp-down limit (`0` disables); raised on tuned vehicles (for example `16.0`) |
| `MOT_DEADZONE` | [`modules/actuators/params.toml`](../../modules/actuators/params.toml) | `0.0` | Smooth stiction feedforward duty (`0` disables) |
| `MOT_SPD_FF` | [`modules/actuators/params.toml`](../../modules/actuators/params.toml) | `0.02` s/rad | Wheel speed feedforward |
| `MOT_SPD_P` | [`modules/actuators/params.toml`](../../modules/actuators/params.toml) | `0.01` s/rad | Wheel speed proportional gain |
| `MOT_SPD_I` | [`modules/actuators/params.toml`](../../modules/actuators/params.toml) | `0.05` 1/rad | Wheel speed integral gain |
| `RATE_YAW_P` | [`modules/control/params.toml`](../../modules/control/params.toml) | `0.5` | Gyroscope yaw-rate proportional gain |
| `RATE_YAW_I` | [`modules/control/params.toml`](../../modules/control/params.toml) | `1.0` 1/s | Gyroscope yaw-rate integral gain |

Check the live values on `/bridge` before tuning PI gains—if `MOT_SLEWRATE`, `MOT_OUT_MAX`, `VEL_ACC_MAX`, or `VEL_DEC_MAX` are still at stock defaults, raise them to match your chassis and power supply limits first.

---

## 2. Environment setup and Flash persistence

All MCU parameters are exposed at runtime through the [ROS2 Bridge](ros2-bridge.md) (`/bridge`) and automatically persisted to MCU Flash when updated via `ros2 param set`.

In a non-interactive shell or SSH session on the companion computer, export the Bridge environment (DDS domain, `CYCLONEDDS_URI`, and `RMW_IMPLEMENTATION`) before calling `ros2 param`:

```bash
set -a && source ~/.config/vehkernel/bridge.env && set +a
```

> [!NOTE]
> `ros2 param set /bridge <PARAM> <VALUE>` forwards the parameter write over the Link to the MCU, where `param_storage` persists it to Flash. Remember the single-bank Flash rule ([Architecture](../reference/architecture.md#flash-layout-and-safety-invariants)): Flash sectors are never erased while armed, so disarm after tuning if many entries were appended.

---

## 3. Step-by-step tuning order

Tune from the inside out so each loop stabilizes on a well-behaved inner stage:

1. **Stiction deadzone and velocity feedforward (`MOT_DEADZONE`, `MOT_SPD_FF`):**
   - Raise `MOT_DEADZONE` just high enough to overcome static drivetrain friction on smooth ramp-in without causing zero-speed motor hum.
   - Adjust `MOT_SPD_FF` so open-loop steady-state DC gain $K$ sits near `1.00` before relying on `MOT_SPD_I`.
2. **Wheel velocity PI (`MOT_SPD_P`, `MOT_SPD_I`):**
   - Raise `MOT_SPD_P` and `MOT_SPD_I` incrementally while commanding linear velocity steps on `/cmd_vel`.
   - Monitor `/vehkernel/wheel_encoders` at rest (`v_cmd = 0, w_cmd = 0`): stop raising gains well before encoder quantization triggers zero-speed chatter.
3. **Gyroscope yaw-rate PI (`RATE_YAW_P`, `RATE_YAW_I`):**
   - Once wheel loops track cleanly, raise `RATE_YAW_P` and `RATE_YAW_I` incrementally using angular velocity steps on `/cmd_vel`.

```bash
# Example: applying tuned inner-loop gains via /bridge (auto-persisted to MCU Flash)
ros2 param set /bridge MOT_DEADZONE 0.03
ros2 param set /bridge MOT_SPD_FF 0.035
ros2 param set /bridge MOT_SPD_P 0.025
ros2 param set /bridge MOT_SPD_I 0.20
ros2 param set /bridge RATE_YAW_P 1.0
ros2 param set /bridge RATE_YAW_I 2.5
```

---

## 4. Separating `cmd_vel -> odom` vs. `cmd_vel_nav -> odom` FOPDT

When identifying First-Order Plus Dead-Time (FOPDT) dynamics $G(s) = \frac{K}{\tau s + 1} e^{-L s}$:

- **`cmd_vel -> odom`:** Send step inputs directly to `/cmd_vel` (bypassing Nav2's `velocity_smoother`). This isolates the true MCU + drivetrain plant ($\tau_{v_x}$, $\tau_{\omega_z}$, $L$).
- **`cmd_vel_nav -> odom`:** Send step inputs through `/cmd_vel_nav` (upstream of `velocity_smoother`). This measures the effective lag seen by Nav2 path controllers (`rpp`, `mppi`, `lqr`), which includes the smoother's `acc_lim_x` / `acc_lim_theta` ramp.

---

## 5. Verification checks

After each parameter step, verify:

1. **Zero-speed encoder stability:** Standard deviation on `/vehkernel/wheel_encoders` at rest remains low (for example `0.013–0.016 rad/s` on C50C) with zero hunting or audible chatter.
2. **Kinematic correlation:** Pearson correlation $r$ between wheel-derived body velocity and `/odom` twist remains near unity ($r \approx 0.998$).
3. **Steady-state accuracy:** DC gain $K \in [0.98, 1.02]$ and steady-state linear velocity error within a few mm/s.

## Further reading

- [C50C V1.1 inner-loop Stage-A report](../reports/c50c-inner-loop-stage-a.md) — latency root-cause investigation and Stage-A quantitative results on C50C V1.1.
- [ROS2 Bridge](ros2-bridge.md) — `/bridge` topics, services, and parameter interface.
- [Driving the wheels](driving.md) — standalone driving, motor bring-up, and safety limits.
