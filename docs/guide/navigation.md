# Autonomous navigation

Vehkernel runs Nav2, localization, and sensor drivers on the companion computer using a TOML **Vehicle Profile** ([ADR-0029](../adr/0029-vehicle-profile-and-pluggable-navigation.md), [spec 0018](../specs/0018-navigation-with-pluggable-sensors.md)). The MCU firmware and [ROS2 Bridge](ros2-bridge.md) remain unchanged: the Bridge publishes `/odom`, `/imu/data`, `/vehkernel/vehicle_status`, and the `odom` -> `base_link` transform, and forwards `/cmd_vel` (`geometry_msgs/msg/TwistStamped`) to the MCU only when armed in `COMPANION` mode.

## Architecture overview

`vehkernel_bringup` assembles the navigation stack from declarative TOML files before launching any ROS2 node:

- **Vehicle Profile** (`bridge/vehkernel_bringup/vehicles/<name>.toml`): defines the robot footprint, velocity/acceleration limits, `[localization]` backend/mode/map, and `[[sensor]]` entries (name, model, mount pose relative to `base_link`, interface settings, and roles `slam`, `localization`, `obstacle`). Shipped profiles are `wheeltec-4wd-diff` and `sitl`.
- **Sensor Class**: fixes the topic and message contract for each sensor kind so Nav2 and localization backends work unchanged across models:
  - `lidar_2d`: `sensor_msgs/LaserScan` on `/<name>/scan`
  - `depth_camera`: `sensor_msgs/PointCloud2` on `/<name>/points` (plus depth/image topics under `/<name>/`)
  - `lidar_3d`, `radar`, `dvl`: reserved in [ADR-0029](../adr/0029-vehicle-profile-and-pluggable-navigation.md)
- **Sensor Model** (`bridge/vehkernel_bringup/sensors/<model>.toml`): defines the ROS2 driver package, executable, parameter template, topic remappings, and `apt_deps`. Shipped models are `lslidar-n10p` and `orbbec-astra-s`.
- **Localization Backend** (`bridge/vehkernel_bringup/localization/<backend>.toml`): publishes the `map` -> `odom` transform and `/map`:
  - `slam_toolbox`: online SLAM (`mode = "mapping"`) or localization against a serialized pose-graph (`mode = "localization"`). Consumes a `lidar_2d` sensor with the `slam` role.
  - `amcl`: `nav2_map_server` + `nav2_amcl` on a saved occupancy grid. Consumes a `lidar_2d` sensor with the `localization` role.
  - `none`: static `map` -> `odom` identity transform and `nav2_map_server` with an empty map (used for SITL and odometry-only dry-runs).

### Speed limits and `MOT_OUT_MAX`

Keep `[limits]` in the vehicle profile below the speed the MCU reaches at `MOT_OUT_MAX` (default `0.3` on `wheeltec-4wd-diff.toml`). If Nav2 plans faster than the MCU's output cap, the controller sees less motion than commanded and overshoots turns or triggers oscillation recoveries.

## Setup

### Companion computer (Ubuntu 24.04)

Run [`tools/setup/vk_setup.py`](../../tools/setup/vk_setup.py) from a Vehkernel checkout on the companion computer ([Environment setup](setup.md)):

```bash
tools/setup/vk_setup.py --role companion --yes \
  --workspace ~/vk_ws \
  --with-navigation \
  --vehicle wheeltec-4wd-diff \
  --build-bridge
```

This installs Nav2, `slam_toolbox`, `robot_state_publisher`, `nav2_map_server`, `nav2_amcl`, `python3-vcstool`, and sensor `apt_deps`, imports [`bridge/vehkernel.repos`](../../bridge/vehkernel.repos) into `~/vk_ws/src`, writes `/etc/udev/rules.d/99-vehkernel-sensors.rules` (leaving `/etc/udev/rules.d/99-vehkernel.rules` for the C50C Link untouched), ensures `dialout` and `plugdev` group membership, and builds `vehkernel_msgs`, `vehkernel_bridge`, `vehkernel_bringup`, and the sensor drivers.

Log out and log back in if `dialout` or `plugdev` was added, then verify:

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

## Bring-up workflows

### 1. SITL navigation dry-run

Run SITL in one terminal inside the development container:

```bash
vk build/sitl/app/vehkernel-sitl --duration 0 --link udp --udp 127.0.0.1:15600
```

In a second terminal on Ubuntu 24.04 with ROS2 Jazzy sourced (`source ~/vk_ws/install/setup.bash`), launch the Bridge and Nav2 using the zero-sensor `sitl` profile:

```bash
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=sitl \
  localization:=none \
  bridge:=true
```

Arm and switch the vehicle to `COMPANION` mode via the Bridge services ([ROS2 Bridge](ros2-bridge.md#topics-services-and-parameters)):

```bash
ros2 service call /vehkernel/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /vehkernel/set_mode vehkernel_msgs/srv/SetMode "{mode_name: COMPANION}"
```

Send a `NavigateToPose` goal (from RViz2 `Nav2 Goal` or `ros2 action send_goal`):

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.5, z: 0.0}, orientation: {w: 1.0}}}}"
```

### 2. Hardware mapping (`slam_toolbox`)

Ensure `vehkernel-bridge.service` is running (or pass `bridge:=true` with `bridge_transport:=serial` and `bridge_serial_device:=/dev/vehkernel-link`):

```bash
source ~/vk_ws/install/setup.bash
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=wheeltec-4wd-diff \
  localization:=slam_toolbox \
  mode:=mapping
```

Drive the vehicle around the space to build a map. When using `teleop_twist_keyboard` from the desktop, pass `stamped:=true` to match the Bridge's `TwistStamped` `/cmd_vel` subscription ([ROS2 Bridge](ros2-bridge.md#driving)):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

Alternatively, switch the RC transmitter to `MANUAL` and drive with the sticks ([Driving the wheels](driving.md#remote-control)).

When the map is complete, save both the `slam_toolbox` pose-graph and the Nav2 occupancy grid under `~/.local/share/vehkernel/maps/<name>/`:

```bash
ros2 run vehkernel_bringup save_map office
```

### 3. Hardware localization and autonomous navigation

Launch in localization mode with `slam_toolbox` or `amcl`, passing the saved map name:

```bash
source ~/vk_ws/install/setup.bash
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=wheeltec-4wd-diff \
  localization:=amcl \
  map:=office
```

For `slam_toolbox` localization instead of `amcl`, pass `localization:=slam_toolbox mode:=localization map:=office`.

In RViz2 on the desktop (`rviz2 -d bridge/vehkernel_bringup/rviz/navigation.rviz`):

1. Confirm the fixed frame is `map` and verify the `/<name>/scan` and `/<name>/points` displays align with the map walls.
2. Use **2D Pose Estimate** to set the initial pose (required for `amcl`, or to relocalize `slam_toolbox`).
3. Arm the vehicle and switch to `COMPANION` mode via the Bridge services (or confirm the operator has enabled `COMPANION`).
4. Use **Nav2 Goal** to send an autonomous navigation goal.

## Safety and RC takeover

- **Operator controls arming and mode**: navigation never arms the vehicle or requests `COMPANION`. Nav2 velocity commands on `/cmd_vel` are ignored by the MCU until the operator explicitly arms and enters `COMPANION` ([Driving the wheels](driving.md#safety-conditions)).
- **Immediate RC takeover**: flipping RC channel `A` switches the MCU into `MANUAL` immediately and drops Bridge setpoints ([ADR-0005](../adr/0005-setpoint-arbitration.md)).
- **Cancel active Nav2 goals before returning to `COMPANION`**: Nav2 does not automatically cancel an active `NavigateToPose` goal when the vehicle leaves `COMPANION`. Cancel the active goal in RViz2 (or via `ros2 action`) before switching back to `COMPANION` so the vehicle does not resume an old trajectory.

## Adding a new sensor model or vehicle profile

1. Create `bridge/vehkernel_bringup/sensors/<model>.toml` following [ADR-0029](../adr/0029-vehicle-profile-and-pluggable-navigation.md) (`[sensor]` metadata, `apt_deps`, `[params]` template, and `[remappings]`).
2. If the driver is not available via `apt`, pin its repository and commit in [`bridge/vehkernel.repos`](../../bridge/vehkernel.repos).
3. Create or update a vehicle profile in `bridge/vehkernel_bringup/vehicles/<profile>.toml` referencing the sensor model, mount `pose`, `roles`, and `interface` (`vendor`, `product`, and optional `serial` or `port_path` for `/dev/vk-<name>` udev symlinks).
4. Re-run `vk_setup.py --role companion --with-navigation --vehicle <profile> --build-bridge` to install any new `apt_deps`, update `99-vehkernel-sensors.rules`, and rebuild.

See [Configuration and code generation](configuration-and-codegen.md) for the broader configuration model.

## Hardware notes (Raspberry Pi 5)

- **Disable Wi-Fi power save for smooth remote RViz2**: Ubuntu on Raspberry Pi 5 enables Wi-Fi power save (`Power save: on`) by default, which buffers ROS2 UDP traffic in sleep intervals and causes 0.5–1.5 s latency spikes and "freeze then teleport" jumps in desktop RViz2 even when `ping` is low and on-board `/odom` is steady at 50 Hz. Disable it immediately and persist via NetworkManager:
  ```bash
  sudo iw dev wlan0 set power_save off
  sudo tee /etc/NetworkManager/conf.d/wifi-powersave-off.conf << 'EOF'
  [connection]
  wifi.powersave = 2
  EOF
  sudo systemctl restart NetworkManager
  ```
- **Remote RViz2 over Wi-Fi**: **Front Depth Cloud** (`/front_camera/points`) is disabled by default in `navigation.rviz` because each 320×240 `PointCloud2` frame is ~1.2 MB and saturates Wi-Fi via UDP fragmentation (on-board Nav2 `voxel_layer` obstacle avoidance still runs locally). For rock-solid 50 Hz `/odom` and `/tf` over Wi-Fi, raise the Linux UDP socket buffers (`rmem_default`/`wmem_default` = 8 MB, `rmem_max`/`wmem_max` = 16 MB) and switch both machines to CycloneDDS (`ros-jazzy-rmw-cyclonedds-cpp`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`) with `<AllowMulticast>spdp</AllowMulticast>` so topic data uses Wi-Fi unicast ([Troubleshooting](troubleshooting.md#rviz2-stutters-freezes-and-teleports-over-wi-fi)).
- **User vehicle profile location**: pass the bare profile name (`vehicle:=wheeltec-4wd-diff`) so `vehkernel_bringup` automatically resolves `~/.config/vehkernel/vehicles/wheeltec-4wd-diff.toml`—the same file updated by `vk_calibrate` L3 extrinsics ([Vehicle Calibration Guide](calibration.md#practical-bring-up-notes)).
- **USB power budget**: running the LSLiDAR N10P, Orbbec Astra S, and C50C V1.1 concurrently exceeds the unassisted per-port USB current budget on a Raspberry Pi 5. Use a powered USB hub or set `usb_max_current_enable=1` in `/boot/firmware/config.txt` (with an official 27 W USB-PD supply) if you see USB `over-current change` kernel messages ([Troubleshooting](troubleshooting.md#usb-over-current-change-on-raspberry-pi-5-with-lidar-and-depth-camera)).
- **Headless SSH USB permissions**: `99-vehkernel-sensors.rules` grants `GROUP="plugdev"` and `MODE="0660"` for USB sensors such as the Orbbec Astra S (`2bc5:0402`), because `TAG+="uaccess"` alone only applies to active local desktop seats and does not grant access over headless SSH sessions.
- **LSLiDAR N10P baud rate**: `lslidar-n10p.toml` configures `lidar_name = "N10_P"`, which runs at `460800` baud over `/dev/vk-front_lidar`.
- **Orbbec Astra S color stream**: `orbbec-astra-s.toml` sets `enable_color = false` because the `2bc5:0402` Astra S hardware variant is depth-only.
