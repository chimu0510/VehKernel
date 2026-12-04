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
  - `rtabmap`: primary 3D/2D SLAM (`mode = "mapping"`) and localization (`mode = "localization"`) backend using a canonical **3-DoF 2D LiDAR ICP + RGB-D** pipeline. Consumes a `lidar_2d` sensor with the `slam` role and an optional `depth_camera` with the `obstacle` role. `rtabmap_odom/icp_odometry` runs Frame-to-Map (F2M) 2D Point-to-Plane ICP odometry on the `lidar_2d` scan (with `deskewing: true` using `time_increment` and `odom` as initial guess, `publish_tf: false`, publishing `/rtabmap/icp_odom`), `icp_odom_tf_broadcaster` publishes future-dated `icp_odom` -> `odom` at 20 Hz (rejecting stale fallback lookups exceeding `max_lookup_skew_sec`), and `rtabmap` subscribes to `/rtabmap/icp_odom` and publishes `map` -> `icp_odom` (preserving the Bridge's `odom` -> `base_link` TF untouched). When a `depth_camera` is present, `depth_range_filter` clips depth to `0.45–2.0` m before `rtabmap_sync/rgbd_sync` feeds `/rtabmap/rgbd_image` to `rtabmap`, which stays 3-DoF planar (`Reg/Force3DoF="true"`) while fusing both 2D LiDAR (12 m) and clipped depth into a 3D OctoMap and projected 2D `/map` (`Grid/Sensor="2"`, `Grid/3D="true"`) and enabling RGB visual Bag-of-Words (BoW) loop closure and global relocalization (`Kp/MaxFeatures="400"`, `Reg/Strategy="2"`). Without a `depth_camera`, `rtabmap` falls back cleanly to 2D LiDAR-only (`Grid/Sensor="0"`, `Reg/Strategy="1"`, `Kp/MaxFeatures="-1"`). Under `rtabmap`, Nav2 switches `local_costmap`, `behavior_server`, and `collision_monitor` local frames to `icp_odom` so wheel slip or entanglement does not scroll the local costmap.
  - `amcl`: `nav2_map_server` + `nav2_amcl` on a saved occupancy grid. Consumes a `lidar_2d` sensor with the `localization` role.
  - `none`: static `map` -> `odom` identity transform and `nav2_map_server` with an empty map (used for SITL and odometry-only dry-runs).

### Speed limits and `MOT_OUT_MAX`

Keep `[limits]` in the vehicle profile below the speed the MCU reaches at `MOT_OUT_MAX` (default `0.3` on `wheeltec-4wd-diff.toml`). If Nav2 plans faster than the MCU's output cap, the controller sees less motion than commanded and overshoots turns or triggers oscillation recoveries.

### Selectable path controllers (`rpp`, `mppi`, `lqr`)

Pass `controller:=rpp` (default), `controller:=mppi`, or `controller:=lqr` to `navigation.launch.py`. For the deterministic gain-scheduled LQR path controller's mathematical formulation, parameter reference, and field-tuning notes, see the [LQR path controller guide](lqr-controller.md). For C50C MCU inner-loop velocity/yaw-rate tuning and the side-by-side `rpp` / `mppi` / `lqr` hardware benchmark, see [MCU inner-loop tuning](mcu-inner-loop-tuning.md) and [Nav2 controller comparison](controller-comparison.md).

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

This installs Nav2, `slam_toolbox`, `rtabmap_ros`, `ros-jazzy-foxglove-bridge`, `robot_state_publisher`, `nav2_map_server`, `nav2_amcl`, `python3-vcstool`, and sensor `apt_deps`, imports [`bridge/vehkernel.repos`](../../bridge/vehkernel.repos) into `~/vk_ws/src`, writes `/etc/udev/rules.d/99-vehkernel-sensors.rules` (leaving `/etc/udev/rules.d/99-vehkernel.rules` for the C50C Link untouched), ensures `dialout` and `plugdev` group membership, and builds `vehkernel_msgs`, `vehkernel_bridge`, `vehkernel_bringup`, and the sensor drivers.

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

### Remote visualization options

Choose between **Foxglove Bridge** (WebSocket/TCP) and **native RViz2** (DDS):

- **Option A — Foxglove Bridge + Lichtblick / Foxglove Studio (recommended over Wi-Fi and when switching networks)**: runs `foxglove_bridge` on the companion computer (`ws://<companion-ip>:8765`). Because traffic uses TCP congestion control with lazy topic subscription, it needs zero cross-host DDS reconfiguration when changing Wi-Fi, Ethernet, or hotspots, and even works with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` on the companion computer.
  - Integrated with navigation:
    ```bash
    ros2 launch vehkernel_bringup navigation.launch.py \
      vehicle:=wheeltec-4wd-diff \
      localization:=rtabmap \
      mode:=mapping \
      foxglove:=true
    ```
    (Pass `foxglove_port:=<port>` to override the default `8765`.)
  - Standalone (useful alongside `sensors.launch.py` or `vk_calibrate`):
    ```bash
    ros2 launch vehkernel_bringup foxglove.launch.py
    ```
  - Client: connect [Lichtblick](https://github.com/lichtblick-suite/lichtblick) (open-source fork) or Foxglove Studio to `ws://<companion-ip>:8765` and import [`bridge/vehkernel_bringup/foxglove/navigation.json`](../../bridge/vehkernel_bringup/foxglove/navigation.json) (2D/3D map, LiDAR, TF, Nav2 `/goal_pose` and `/initialpose`, `/vehkernel/vehicle_status`, and `/vehkernel/set_mode`; heavy topics such as `/cloud_map` and costmaps are disabled by default).
- **Option B — Native RViz2 over CycloneDDS**: best when you want full `nav2_rviz_plugins` action feedback, cancel, and waypoint panels or cross-host ROS2 CLI (`rviz2 -d bridge/vehkernel_bringup/rviz/navigation.rviz`).

## Bring-up workflows

### 1. SITL navigation dry-run

Run SITL in one terminal inside the development container:

```bash
vk build/sitl/app/vehkernel-sitl --duration 0 --link udp --udp 127.0.0.1:15600
```

In a second terminal on Ubuntu 24.04 with ROS2 Jazzy and the workspace sourced, launch the Bridge and Nav2 using the zero-sensor `sitl` profile:

```bash
source ~/.bashrc && source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=sitl \
  localization:=none \
  bridge:=true
```

Switch to `COMPANION` mode first (the MCU accepts `COMPANION` only while disarmed), then arm via the Bridge services ([ROS2 Bridge](ros2-bridge.md#topics-services-and-parameters)):

```bash
source ~/.bashrc && source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 service call /vehkernel/set_mode vehkernel_msgs/srv/SetMode "{mode_name: COMPANION}"
ros2 service call /vehkernel/arm std_srvs/srv/SetBool "{data: true}"
```

Send a `NavigateToPose` goal (from RViz2 `Nav2 Goal` or `ros2 action send_goal`):

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.5, z: 0.0}, orientation: {w: 1.0}}}}"
```

### 2. Hardware mapping (`slam_toolbox`)

Ensure `vehkernel-bridge.service` is running (or pass `bridge:=true` with `bridge_transport:=serial` and `bridge_serial_device:=/dev/vehkernel-link`):

```bash
source ~/.bashrc && source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=wheeltec-4wd-diff \
  localization:=slam_toolbox \
  mode:=mapping
```

Drive the vehicle around the space to build a map. Either switch the RC transmitter to `MANUAL` and drive with the sticks ([Driving the wheels](driving.md#remote-control)), or switch to `COMPANION`, arm (from a shell with `~/vk_ws/install/setup.bash` sourced so `vehkernel_msgs/srv/SetMode` resolves), and drive with `teleop_twist_keyboard --ros-args -p stamped:=true` ([ROS2 Bridge](ros2-bridge.md#driving)):

```bash
# On the companion computer (or any host with ~/vk_ws built):
source ~/.bashrc && source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 service call /vehkernel/set_mode vehkernel_msgs/srv/SetMode "{mode_name: COMPANION}"
ros2 service call /vehkernel/arm std_srvs/srv/SetBool "{data: true}"

# On the desktop (or companion):
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

When the map is complete, save both the `slam_toolbox` pose-graph and the Nav2 occupancy grid under `~/.local/share/vehkernel/maps/<name>/`:

```bash
source ~/.bashrc && source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 run vehkernel_bringup save_map office
```

### 3. Hardware 3D/2D mapping (`rtabmap`)

To build a 3D map (`/cloud_map` and OctoMap) alongside a fused 2D `/map` occupancy grid using `rtabmap`:

```bash
source ~/.bashrc && source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=wheeltec-4wd-diff \
  localization:=rtabmap \
  mode:=mapping
```

In `mapping` mode without `map:=`, `/rtabmap` initializes a fresh active database at `~/.local/share/vehkernel/rtabmap_active.db` (`--delete_db_on_start`). `rtabmap_odom/icp_odometry` runs Frame-to-Map (F2M) 2D Point-to-Plane ICP odometry on `/front_lidar/scan` (with `deskewing: true` and `odom` as initial guess, `publish_tf: false`) and publishes `/rtabmap/icp_odom`, while `icp_odom_tf_broadcaster` publishes future-dated `icp_odom -> odom` at 20 Hz (rejecting stale fallback lookups exceeding `max_lookup_skew_sec`), forming the `map -> icp_odom -> odom -> base_link` TF chain (`odom -> base_link` stays owned by the Bridge). `rtabmap` stays 3-DoF planar (`Reg/Force3DoF: "true"`) with robust optimization (`Optimizer/Robust: "true"`, `RGBD/OptimizeMaxError: "0"`) and `RGBD/NeighborLinkRefining: "false"` so it preserves the 10 Hz F2M `icp_odometry` neighbor links rather than overwriting them with sparse frame-to-frame ICP. When a `depth_camera` with the `obstacle` role is present, `depth_range_filter` clips `/front_camera/depth/image_raw` to `0.45–2.2` m and `rtabmap_sync/rgbd_sync` feeds `/rtabmap/rgbd_image` to `rtabmap`, fusing 2D LiDAR (`0.25–8.0` m) and clipped depth into a noise-filtered 2D `/map` (`Grid/Sensor: "2"`, `Grid/3D: "false"`, `Grid/NoiseFilteringRadius: "0.10"`) while enabling RGB visual Bag-of-Words (BoW) loop closure and global relocalization (`Kp/MaxFeatures: "400"`) with 360° LiDAR ICP transform verification (`Reg/Strategy: "1"`, `RGBD/ProximityAngle: "180"`, `RGBD/ProximityMaxGraphDepth: "0"`, `Icp/RangeMin: "0.25"`). Meanwhile, `/front_camera/points` feeds `local_costmap`'s `voxel_layer` for dynamic obstacle marking and clearing, and `global_costmap` disables `voxel_layer` because static 3D height features already live in `/map`. Without a `depth_camera`, `rtabmap` falls back cleanly to 2D LiDAR-only (`Grid/Sensor: "0"`, `Reg/Strategy: "1"`, `Kp/MaxFeatures: "-1"`). `Mem/NotLinkedNodesKept: "false"` prevents stationary nodes from bloating the database.

Save both the 3D RTAB-Map database (`rtabmap.db`) and the fused 2D Nav2 occupancy grid (`map.yaml`, `map.pgm`) under `~/.local/share/vehkernel/maps/<name>/`:

```bash
source ~/.bashrc && source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 run vehkernel_bringup save_map office
```

By default `--backend auto` probes live ROS2 services for `/rtabmap/backup` or `/slam_toolbox/serialize_map`. You can also pass `--backend rtabmap` explicitly, or save an existing database offline with `--rtabmap-db <path>` (which skips the `/rtabmap/backup` call). Saving `map.yaml` and `map.pgm` alongside `rtabmap.db` allows `amcl` and Nav2 to reuse the same 3D-fused 2D grid.

### 4. Hardware localization and autonomous navigation

Choose the localization backend to match the vehicle's sensors and operating conditions:

- **`rtabmap`**: primary mapping and localization backend when 3D height features in `/map`, RGB visual BoW loop closure and global relocalization, and wheel-entanglement resilience (`icp_odometry` + `icp_odom` local costmap frames) are needed.
- **`amcl`**: lightweight 2D localization on a static `/map` (compatible with 3D-projected `map.yaml`/`map.pgm` saved by `rtabmap`), well suited for low-CPU navigation and future discrete 2D multi-floor map switching.
- **`slam_toolbox`**: lightweight 2D LiDAR-only mapping and localization fallback when no depth camera is used.

Launch in localization mode with `rtabmap`, `slam_toolbox`, or `amcl`, passing the saved map name (missing map files fail fast before nodes start):

```bash
source ~/.bashrc && source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=wheeltec-4wd-diff \
  localization:=amcl \
  map:=office
```

For `rtabmap` localization against `~/.local/share/vehkernel/maps/office/rtabmap.db` (sets `Mem/IncrementalMemory="false"` and `Mem/InitWMWithAllNodes="true"`):

```bash
source ~/.bashrc && source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
ros2 launch vehkernel_bringup navigation.launch.py \
  vehicle:=wheeltec-4wd-diff \
  localization:=rtabmap \
  mode:=localization \
  map:=office
```

For `slam_toolbox` localization instead of `amcl`, pass `localization:=slam_toolbox mode:=localization map:=office`. To override backend parameters across `rtabmap`, `slam_toolbox`, or `amcl`, pass `localization_params_file:=<path>` to `navigation.launch.py` (or `params_file:=<path>` to `localization.launch.py`).

> **3-DoF planar RGB-D + LiDAR in `rtabmap`**: `rtabmap` runs in 3-DoF planar mode (`Reg/Force3DoF="true"`, `RGBD/ForceOdom3DoF="true"`, `Optimizer/GravitySigma="0"`, `RGBD/NeighborLinkRefining="false"`) with F2M 2D Point-to-Plane `icp_odometry` on `/<lidar>/scan` while fusing 2D LiDAR and clipped RGB-D (`depth_range_filter` + `rtabmap_sync/rgbd_sync`) into `/cloud_map` and a noise-filtered 2D `/map`. To override any `rtabmap` parameter, pass `localization_params_file:=<path>` to `navigation.launch.py` (or `params_file:=<path>` to `localization.launch.py`).
>
> **Multi-floor buildings and elevators**: The C50C V1.1 hardware has no barometer, and MCU/Bridge `/odom` clamps `z = 0`. Naive double-integration of `accel_z` drifts rapidly (~15 m over 20 s from static bias), so `rtabmap` cannot separate identical floor plans by continuous Z estimation alone. Instead, use the companion-side `elevator_monitor` node (`elevator_monitor:=true`, `elevator_monitor_dry_run:=true` by default) to detect stationary `/imu/data` `accel_z` elevator pulses and pause/split RTAB-Map sessions (`/rtabmap/pause`, `/rtabmap/trigger_new_map`, `/rtabmap/resume`) across floors. Before disabling dry-run (`elevator_monitor_dry_run:=false`), record an elevator test bag to validate thresholds:
> ```bash
> ros2 bag record /imu/data /odom /rtabmap/icp_odom /front_lidar/scan
> ```

In RViz2 on the desktop (`rviz2 -d bridge/vehkernel_bringup/rviz/navigation.rviz`):

1. Confirm the fixed frame is `map` and verify the `/<name>/scan` and `/<name>/points` displays align with the map walls.
2. `amcl` auto-initializes at `(0, 0, 0)` on launch so Nav2 activates immediately; use **2D Pose Estimate** (`/initialpose`) whenever the vehicle starts away from or rotated relative to the map origin, or to seed or relocalize `slam_toolbox` and `rtabmap` immediately (when RGB is active, `rtabmap` also performs RGB visual BoW global relocalization automatically).
3. Switch to `COMPANION` mode and arm the vehicle from a shell on the companion computer (or any host with `vehkernel_msgs` built and sourced—otherwise `ros2 service call` reports `The passed service type is invalid`):
   ```bash
   source ~/.bashrc && source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
   ros2 service call /vehkernel/set_mode vehkernel_msgs/srv/SetMode "{mode_name: COMPANION}"
   ros2 service call /vehkernel/arm std_srvs/srv/SetBool "{data: true}"
   ```
4. Use **Nav2 Goal** to send an autonomous navigation goal. To stop and disarm afterwards, call `/vehkernel/arm` with `{data: false}`.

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

## Network and DDS tuning (Wi-Fi)

When monitoring or teleoperating the companion computer over Wi-Fi, four host-level settings keep `/odom` and `/tf` steady at 50 Hz with low latency (< 20 ms) and prevent CycloneDDS reliable-retransmission storms from saturating the link during SLAM mapping ([Troubleshooting](troubleshooting.md#rviz2-stutters-freezes-and-teleports-over-wi-fi)):

1. **Disable Wi-Fi power save permanently** (Ubuntu on Raspberry Pi 5 and desktop laptops enables `Power save: on` by default, buffering UDP frames in sleep intervals):
   ```bash
   sudo iw dev wlan0 set power_save off
   sudo tee /etc/NetworkManager/conf.d/wifi-powersave-off.conf << 'EOF'
   [connection]
   wifi.powersave = 2
   EOF
   sudo systemctl restart NetworkManager
   ```
   Verify with `iw dev wlan0 get power_save` (expected: `Power save: off`). On a desktop connecting over Wi-Fi or hosting a Wi-Fi hotspot, apply the same `wifi-powersave-off.conf` using its wireless interface (for example `wlp7s0`). When hosting a laptop Wi-Fi hotspot, prefer 5 GHz (for example channel 36) over congested 2.4 GHz:
   ```bash
   nmcli connection modify <hotspot-name> 802-11-wireless.band a 802-11-wireless.channel 36
   nmcli connection up <hotspot-name>
   ```

2. **Raise Linux UDP socket buffers on both the companion computer and desktop** (the 208 KB kernel default drops fragmented ROS2 messages under load):
   ```bash
   sudo tee /etc/sysctl.d/99-ros2-udp.conf << 'EOF'
   net.core.rmem_max=16777216
   net.core.rmem_default=8388608
   net.core.wmem_max=16777216
   net.core.wmem_default=8388608
   EOF
   sudo sysctl --system
   ```

3. **Switch both machines to CycloneDDS with pinned interface, explicit peer, and anti-storm throttling** (`AllowMulticast=spdp` with `<Peers>` forces topic traffic over Wi-Fi unicast and keeps discovery reliable on multi-homed hosts; the `<Internal>` limits prevent fragmented `/map` or point-cloud retries from starving SSH):
   ```bash
   sudo apt update && sudo apt install -y ros-jazzy-rmw-cyclonedds-cpp
   mkdir -p ~/.config/vehkernel
   cat > ~/.config/vehkernel/cyclonedds.xml << 'EOF'
   <?xml version="1.0" encoding="UTF-8" ?>
   <CycloneDDS xmlns="https://cdds.io/config">
     <Domain Id="any">
       <General>
         <Interfaces>
           <NetworkInterface name="<local-iface>"/>
         </Interfaces>
         <AllowMulticast>spdp</AllowMulticast>
         <MaxMessageSize>1400B</MaxMessageSize>
         <FragmentSize>1400B</FragmentSize>
       </General>
       <Discovery>
         <Peers>
           <Peer address="<remote-peer-ip>"/>
         </Peers>
       </Discovery>
       <Internal>
         <SocketReceiveBufferSize min="8MB"/>
         <AutoReschedNackDelay>200ms</AutoReschedNackDelay>
         <RetransmitMerging>adaptive</RetransmitMerging>
         <MaxQueuedRexmitBytes>512kB</MaxQueuedRexmitBytes>
         <BurstSize>
           <MaxRexmit>64kB</MaxRexmit>
         </BurstSize>
         <Watermarks>
           <WhcHigh>500kB</WhcHigh>
         </Watermarks>
       </Internal>
     </Domain>
   </CycloneDDS>
   EOF
   ```
   Replace `<local-iface>` with the machine's active interface (for example `wlan0` or `eth0` on the companion computer, `enp8s0` or `wlp7s0` on the desktop) and `<remote-peer-ip>` with the other machine's IP on the same subnet.

   Add the environment variables to `~/.bashrc` on **both** machines (using the same `ROS_DOMAIN_ID`):
   ```bash
   export ROS_DOMAIN_ID=10
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   export CYCLONEDDS_URI=file://$HOME/.config/vehkernel/cyclonedds.xml
   ```
   On the **companion computer**, also add them to `~/.config/vehkernel/bridge.env` (using an absolute path, not `$HOME`) and restart the Bridge service:
   ```bash
   # Inside ~/.config/vehkernel/bridge.env:
   ROS_DOMAIN_ID=10
   RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   CYCLONEDDS_URI=file:///home/<user>/.config/vehkernel/cyclonedds.xml
   ```
   ```bash
   systemctl --user restart vehkernel-bridge.service
   ```
   Open new shells (or `source ~/.bashrc`) on both machines before starting `navigation.launch.py` and `rviz2`.

4. **Reduce remote RViz2 subscriptions during mapping over Wi-Fi**: `navigation.rviz` disables **Front Depth Cloud** (`/front_camera/points`, ~1.2 MB/frame) by default while on-board Nav2 `voxel_layer` obstacle avoidance continues running locally. While mapping over Wi-Fi, also keep **Global Costmap**, **Local Costmap**, and `/cloud_map` disabled in RViz2 and subscribe only to `/map`, **Front LiDAR**, and **TF**; inspect saved 3D maps offline after `save_map`.

### Switching Wi-Fi or Ethernet networks

Whenever you move the companion computer or desktop between a router, Ethernet, a different Wi-Fi SSID, or a laptop Wi-Fi hotspot, update both hosts. CycloneDDS binds its unicast UDP socket to the IP address active when each process starts and does **not** re-bind automatically when an IP changes—leaving `vehkernel-bridge.service` or `ros2-daemon` on the old IP breaks both remote RViz2 discovery and local TF lookups on the companion computer.

#### Profile-based switching (recommended)

Use `tools/setup/vk_net.py` to manage per-network CycloneDDS profiles (`~/.config/vehkernel/networks/<profile>.xml` symlinked to `~/.config/vehkernel/cyclonedds.xml`) and restart the affected ROS2 services automatically.

1. **One-time setup (on both desktop and companion computer)**:
   Copy the example profile file and fill in `default_role` (`desktop` or `companion`) and your `[profiles.<name>]` entries (such as `lan` and `hotspot`, with `desktop_interface`, `desktop_ip`, `companion_interface`, `companion_ip`, and `companion_ssh`):
   ```bash
   cp tools/setup/cyclonedds/networks.toml.example ~/.config/vehkernel/networks.toml
   tools/setup/vk_net.py render
   ```
   `render` generates `~/.config/vehkernel/networks/<name>.xml` for each profile using the host's `default_role`.

2. **Switch networks**:
   From the desktop, switch both the desktop and the companion computer in one command:
   ```bash
   tools/setup/vk_net.py use <profile> --sync-companion
   ```
   Or switch a single host (either explicitly or by auto-detecting the active profile from current IPv4 addresses):
   ```bash
   tools/setup/vk_net.py use <profile>
   # Or auto-detect from current IPv4 addresses:
   tools/setup/vk_net.py auto
   ```
   `use` points the `~/.config/vehkernel/cyclonedds.xml` symlink to `~/.config/vehkernel/networks/<profile>.xml` and restarts `ros2 daemon` (plus `vehkernel-bridge.service` on the companion computer).

3. **Check active profile and restart ROS2 apps**:
   ```bash
   tools/setup/vk_net.py status
   ```
   `status` shows the active profile, symlink target, and detected interfaces. Restart `rviz2` and any running launch files on both machines so every participant reloads `cyclonedds.xml`, then verify discovery on the desktop with `ros2 node list`.

#### Manual fallback

If you are not using `networks.toml`, update both hosts manually in the following order:

1. **Find the active interface names and IP addresses on both machines**:
   ```bash
   # Run on both desktop and companion computer:
   ip -4 -brief addr
   ```
   If the companion computer connects to an Ubuntu laptop Wi-Fi hotspot (typically `10.42.0.0/24`), find its IP from the desktop:
   ```bash
   cat /var/lib/NetworkManager/dnsmasq-*.leases
   # Or via ARP table (replace wlp7s0 with the hotspot interface):
   ip neigh show dev wlp7s0
   ```

2. **Update `~/.config/vehkernel/cyclonedds.xml` on both machines**:
   - **Desktop** (`~/.config/vehkernel/cyclonedds.xml`): set `<NetworkInterface name="..."/>` to the active interface (for example `enp8s0` for Ethernet or `wlp7s0` for Wi-Fi/hotspot) and `<Peer address="..."/>` to the companion computer's new IP (for example `192.168.0.172` or `10.42.0.54`).
   - **Companion computer** (`~/.config/vehkernel/cyclonedds.xml`): set `<NetworkInterface name="..."/>` to the active interface (for example `wlan0` or `eth0`) and `<Peer address="..."/>` to the desktop's new IP (for example `192.168.0.138` or `10.42.0.1`).
   - Check that `~/.config/vehkernel/bridge.env` on the companion computer and `~/.bashrc` on both machines still share the same `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, and `CYCLONEDDS_URI`.

3. **Restart `vehkernel-bridge.service` and the ROS2 daemon on the companion computer**:
   ```bash
   # Export XDG_RUNTIME_DIR when running systemctl --user over non-interactive SSH:
   export XDG_RUNTIME_DIR="/run/user/$(id -u)"
   systemctl --user restart vehkernel-bridge.service
   ros2 daemon stop && ros2 daemon start
   ```
   Confirm the Bridge socket is bound to the new IP (not the old subnet):
   ```bash
   ss -ulnp | grep bridge
   ```
   > If `systemctl --user restart` stalls because the old `bridge` process is retrying writes to the vanished IP (`ddsi_udp_conn_write ... failed`), force-stop that old PID and run `systemctl --user start vehkernel-bridge.service`.

4. **Restart the ROS2 daemon and any open ROS2 processes on the desktop**:
   ```bash
   source ~/.bashrc && source /opt/ros/jazzy/setup.bash
   ros2 daemon stop && ros2 daemon start
   ```
   Also restart `rviz2` and any running launch files on both machines so every participant reloads `cyclonedds.xml`.

5. **Verify cross-host discovery before launching navigation**:
   ```bash
   # On the desktop:
   ros2 node list
   ros2 topic list | grep -E "odom|imu|tf"
   ```
   `/bridge`, `/odom`, `/imu/data`, and `/tf` should appear within 1–2 seconds. Then start `navigation.launch.py` on the companion computer and `rviz2` on the desktop.

## Hardware notes (Raspberry Pi 5)

- **User vehicle profile location**: pass the bare profile name (`vehicle:=wheeltec-4wd-diff`) so `vehkernel_bringup` automatically resolves `~/.config/vehkernel/vehicles/wheeltec-4wd-diff.toml`—the same file updated by `vk_calibrate` L3 extrinsics ([Vehicle Calibration Guide](calibration.md#practical-bring-up-notes)).
- **USB power budget**: running the LSLiDAR N10P, Orbbec Astra S, and C50C V1.1 concurrently exceeds the unassisted per-port USB current budget on a Raspberry Pi 5. Use a powered USB hub or set `usb_max_current_enable=1` in `/boot/firmware/config.txt` (with an official 27 W USB-PD supply) if you see USB `over-current change` kernel messages ([Troubleshooting](troubleshooting.md#usb-over-current-change-on-raspberry-pi-5-with-lidar-and-depth-camera)).
- **Headless SSH USB permissions**: `99-vehkernel-sensors.rules` grants `GROUP="plugdev"` and `MODE="0660"` for USB sensors such as the Orbbec Astra S (`2bc5:0402`), because `TAG+="uaccess"` alone only applies to active local desktop seats and does not grant access over headless SSH sessions.
- **LSLiDAR N10P baud rate**: `lslidar-n10p.toml` configures `lidar_name = "N10_P"`, which runs at `460800` baud over `/dev/vk-front_lidar`.
- **Orbbec Astra S RGB + depth stream**: the Orbbec Astra S (`2bc5:0402`) exposes both OpenNI2 RGB and structured-light IR depth on `2bc5:0402`. `orbbec-astra-s.toml` enables `enable_color = true`, `depth_registration = true`, and `color_depth_synchronization = true` at `320x240@30fps` (with `enable_ir = false`, because OpenNI2 on the non-UVC Astra S cannot stream raw IR and color simultaneously).
