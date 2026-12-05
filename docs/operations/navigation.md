# Autonomous Navigation

This runbook covers launching, operating, and troubleshooting Vehkernel's Nav2, localization, and sensor stack on the companion computer ([ADR-0029](../adr/0029-vehicle-profile-and-pluggable-navigation.md), [Spec 0018](../specs/0018-navigation-with-pluggable-sensors.md)). For the underlying TOML schema, sensor classes, `rtabmap` 3-DoF ICP pipeline, costmaps, and planner internals, see [Navigation Architecture](../reference/navigation-architecture.md).

## Setup

### Companion computer (Ubuntu 24.04)

Run [`tools/setup/vk_setup.py`](../../tools/setup/vk_setup.py) from a Vehkernel checkout on the companion computer ([Environment setup](../getting-started/setup.md)):

```bash
tools/setup/vk_setup.py --role companion --yes \
  --workspace ~/vk_ws \
  --with-navigation \
  --vehicle wheeltec-4wd-diff \
  --build-bridge
```

Verify the installation:

```bash
tools/setup/vk_setup.py --role companion \
  --workspace ~/vk_ws \
  --with-navigation \
  --vehicle wheeltec-4wd-diff \
  --build-bridge \
  --check
```

### Desktop machine (Ubuntu 24.04)

Install RViz2, the Nav2 RViz plugins (`ros-jazzy-nav2-rviz-plugins`), and `teleop_twist_keyboard`:

```bash
tools/setup/vk_setup.py --role desktop --yes
tools/setup/vk_setup.py --role desktop --check
```

### Remote visualization: Foxglove vs. RViz2

- **Foxglove Bridge + Lichtblick / Foxglove Studio (recommended over Wi-Fi)**: pass `foxglove:=true` (default port `8765`, override with `foxglove_port:=<port>`) or launch standalone (`ros2 launch vehkernel_bringup foxglove.launch.py`). Connect to `ws://<companion-ip>:8765` and import [`bridge/vehkernel_bringup/foxglove/navigation.json`](../../bridge/vehkernel_bringup/foxglove/navigation.json). Requires zero DDS reconfiguration across network changes.
- **Native RViz2 over CycloneDDS**: run `rviz2 -d bridge/vehkernel_bringup/rviz/navigation.rviz` on the desktop for full `nav2_rviz_plugins` action feedback, cancel, and waypoint panels. Configure Wi-Fi/DDS per [Companion Networking](companion-networking.md) first.

## Selecting a Controller

Pass `controller:=rpp` (default), `controller:=mppi`, or `controller:=lqr` to `navigation.launch.py`:

- **`lqr`**: deterministic gain-scheduled Frenet LQR controller with built-in direction-aware in-place alignment and 4-stage escape-safe dynamic speed regulation ([LQR Controller](../reference/lqr-controller.md)).
- **`mppi`**: sampling-based Model Predictive Path Integral controller (`10 Hz`, `600` trajectories on RPi 5).
- **`rpp`**: Regulated Pure Pursuit baseline.

See [Controller Benchmark](../reports/controller-benchmark.md) for side-by-side hardware performance and the decision matrix.

## Bring-Up Workflows

### 1. SITL Navigation Dry-Run

Start SITL in the development container:

```bash
vk build/sitl/app/vehkernel-sitl --duration 0 --link udp --udp 127.0.0.1:15600
```

In a second terminal on Ubuntu 24.04 with ROS2 Jazzy and `~/vk_ws` sourced, launch the Bridge and Nav2 using the zero-sensor `sitl` profile:

```bash
source ~/.bashrc && source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=sitl \
  localization:=none \
  bridge:=true
```

Request `COMPANION` (accepted only while disarmed), arm ([ROS2 Bridge](ros2-bridge.md#topics-services-and-parameters)), and send a `NavigateToPose` goal:

```bash
ros2 service call /vehkernel/set_mode vehkernel_msgs/srv/SetMode "{mode_name: COMPANION}"
ros2 service call /vehkernel/arm std_srvs/srv/SetBool "{data: true}"
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.5, z: 0.0}, orientation: {w: 1.0}}}}"
```

### 2. Hardware Mapping (`slam_toolbox` or `rtabmap`)

Ensure `vehkernel-bridge.service` is running (or pass `bridge:=true` with `bridge_transport:=serial` and `bridge_serial_device:=/dev/vehkernel-link`). When launching over SSH, match the Bridge's `ROS_DOMAIN_ID` and DDS config ([Companion Networking](companion-networking.md)):

```bash
set -a && source ~/.config/vehkernel/bridge.env && set +a
source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
```

- **2D LiDAR mapping (`slam_toolbox`)**:
  ```bash
  ros2 launch vehkernel_bringup navigation.launch.py \
    vehicle:=wheeltec-4wd-diff \
    localization:=slam_toolbox \
    mode:=mapping
  ```
- **3D/2D LiDAR ICP + RGB-D mapping (`rtabmap`)**:
  ```bash
  ros2 launch vehkernel_bringup navigation.launch.py \
    vehicle:=wheeltec-4wd-diff \
    localization:=rtabmap \
    mode:=mapping
  ```
  In `mapping` mode without `map:=`, `rtabmap` initializes a fresh database at `~/.local/share/vehkernel/rtabmap_active.db`, runs 3-DoF F2M 2D Point-to-Plane `icp_odometry`, clips RGB-D depth to `0.45–2.2` m (`depth_range_filter`), and fuses 2D LiDAR (`0.25–8.0` m, `Grid/RangeMax: "8.0"`) with clipped depth into a projected 2D `/map` (`Grid/3D: "false"`, `Reg/Strategy: "1"`). See [Navigation Architecture](../reference/navigation-architecture.md#rtabmap-3-dof-icp--rgb-d-pipeline) for full pipeline details.

Drive the vehicle to build the map—either via RC sticks in `MANUAL` ([Driving the wheels](driving.md#remote-control)) or via `COMPANION` + `teleop_twist_keyboard --ros-args -p stamped:=true`:

```bash
ros2 service call /vehkernel/set_mode vehkernel_msgs/srv/SetMode "{mode_name: COMPANION}"
ros2 service call /vehkernel/arm std_srvs/srv/SetBool "{data: true}"
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

### 3. Saving a Map

Save the map under `~/.local/share/vehkernel/maps/<name>/`:

```bash
source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 run vehkernel_bringup save_map office
```

- Under `slam_toolbox`, `save_map` saves both the serialized pose-graph and the Nav2 occupancy grid (`map.yaml`, `map.pgm`).
- Under `rtabmap`, `save_map` backs up `rtabmap.db` **and** saves `map.yaml`/`map.pgm` so `amcl` can also reuse the 3D-fused 2D grid. Pass `--backend rtabmap` explicitly or `--rtabmap-db <path>` to export an existing database offline.

### 4. Hardware Localization & Autonomous Navigation

Choose the backend that matches your environment:

- **`rtabmap`**: primary localization when 3D height features, RGB BoW loop closure/relocalization, and wheel-entanglement resilience (`icp_odom`) are needed.
- **`amcl`**: lightweight 2D localization on a saved `map.yaml`/`map.pgm` (including grids exported from `rtabmap`).
- **`slam_toolbox`**: lightweight 2D LiDAR-only localization fallback.

Launch in localization mode (missing map files fail fast before nodes start):

```bash
# AMCL
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=wheeltec-4wd-diff localization:=amcl map:=office controller:=lqr

# RTAB-Map
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=wheeltec-4wd-diff localization:=rtabmap mode:=localization map:=office controller:=lqr

# slam_toolbox
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=wheeltec-4wd-diff localization:=slam_toolbox mode:=localization map:=office controller:=lqr
```

To override localization parameters, pass `localization_params_file:=<path>` to `navigation.launch.py` (or `params_file:=<path>` to `localization.launch.py`). For multi-floor elevator splitting in `rtabmap`, enable `elevator_monitor:=true` (`elevator_monitor_dry_run:=true` by default; validate thresholds on a recorded bag before setting `elevator_monitor_dry_run:=false`).

### 5. Opening RViz2 on the Development Host

Ensure the development host has the desktop packages (`tools/setup/vk_setup.py --role desktop`) and that `ROS_DOMAIN_ID` and CycloneDDS match the companion computer ([Companion Networking](companion-networking.md)). From the repository root on the development host:

```bash
source /opt/ros/jazzy/setup.bash
# Confirm domain and CycloneDDS match the companion computer
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} RMW=${RMW_IMPLEMENTATION:-default} URI=${CYCLONEDDS_URI:-unset}"
ros2 topic list | grep -E '^/(odom|tf|map|plan|.*scan)$'

# Full navigation view (map, costmaps, planned path, Nav2 panel, 2D Pose Estimate / Nav2 Goal):
rviz2 -d bridge/vehkernel_bringup/rviz/navigation.rviz

# Lightweight Bridge-only view (TF + /odom + IMU, no Nav2 plugins):
# rviz2 -d bridge/vehkernel_bridge/rviz/bridge.rviz
```

Once RViz2 opens:

1. Set **Fixed Frame** to `map` and confirm `/<name>/scan` aligns with map walls.
2. `amcl` auto-initializes at `(0, 0, 0)`; use **2D Pose Estimate** (`/initialpose`) if the robot starts elsewhere or to seed `slam_toolbox`/`rtabmap`.
3. Switch to `COMPANION` and arm (`/vehkernel/set_mode` then `/vehkernel/arm`), then send a **Nav2 Goal**. Disarm with `{data: false}` when finished.

> [!TIP]
> Over Wi-Fi, uncheck heavy costmap or point-cloud displays in RViz2—or launch with `foxglove:=true` (`foxglove_bridge` WebSocket)—to avoid DDS retransmit jitter ([Companion Networking](companion-networking.md#remote-visualization-foxglove-vs-rviz2-over-wi-fi)).

## Safety and RC Takeover

- **Operator controls arming and mode**: navigation never arms the vehicle or requests `COMPANION`.
- **Immediate RC takeover**: flipping RC channel `A` switches the MCU to `MANUAL` immediately and drops Bridge setpoints ([ADR-0005](../adr/0005-setpoint-arbitration.md)).
- **Cancel active Nav2 goals before returning to `COMPANION`**: Nav2 does not auto-cancel an active `NavigateToPose` goal when leaving `COMPANION`. Cancel it in RViz2 or via `ros2 action` before re-entering `COMPANION`.

## Quick Troubleshooting

- **RViz2 stutters, drops TF, or misses `/odom` over Wi-Fi**: check `ROS_DOMAIN_ID`, disable Wi-Fi power save, raise UDP buffers, and configure CycloneDDS unicast ([Companion Networking](companion-networking.md)).
- **Raspberry Pi 5 USB `over-current change` or sensor drops**: use a powered USB hub or set `usb_max_current_enable=1` in `/boot/firmware/config.txt` with a 27 W USB-PD supply ([Navigation Architecture](../reference/navigation-architecture.md#raspberry-pi-5-hardware-notes), [Troubleshooting](troubleshooting.md)).
- **Robot overshoots turns or oscillates at speed**: verify `[limits]` stay below the speed at `MOT_OUT_MAX` and tune the MCU inner loop ([MCU Inner-Loop Tuning](mcu-inner-loop-tuning.md)).
- **False floor obstacles or misaligned LiDAR/camera**: run the 6-stage `vk_verify` check ([Sensor Verification](sensor-verification.md)) and `vk_calibrate` ([Vehicle Calibration](calibration.md)).
