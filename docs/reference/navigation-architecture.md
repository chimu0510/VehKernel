# Navigation Architecture

This reference documents how `vehkernel_bringup` assembles the ROS2 navigation stack from declarative TOML profiles, sensor models, localization backends, costmap configurations, planners, recovery behaviors, and MCU speed-limit sizing ([ADR-0029](../adr/0029-vehicle-profile-and-pluggable-navigation.md), [Spec 0018](../specs/0018-navigation-with-pluggable-sensors.md), [Configuration and Code Generation](configuration-and-codegen.md)).

## Vehicle Profile TOML Schema (`profile.py`)

`bridge/vehkernel_bringup/vehkernel_bringup/profile.py` resolves a bare profile name (for example `vehicle:=wheeltec-4wd-diff`) first from `~/.config/vehkernel/vehicles/<name>.toml` and then from `bridge/vehkernel_bringup/vehicles/<name>.toml`. Shipped profiles are `wheeltec-4wd-diff` and `sitl`.

Each profile defines:

- `[footprint]`: `polygon` (2D vertices in `base_link`, e.g., `[[0.155, 0.340], [0.155, -0.340], [-0.480, -0.340], [-0.480, 0.340]]`) and `base_height` (m above ground for `base_link` -> `base_footprint`).
- `[limits]`: `max_vel_x`, `min_vel_x`, `max_vel_y`, `max_vel_theta`, `acc_lim_x`, `decel_lim_x`, `acc_lim_y`, `acc_lim_theta`, `decel_lim_theta`. `profile.py` overlays these onto Nav2 `controller_server` (`rpp`, `mppi`, `lqr`) and `velocity_smoother`.
- `[localization]`: default `backend` (`slam_toolbox`, `rtabmap`, `amcl`, `none`), `mode` (`mapping`, `localization`), and `map` name.
- `[[sensor]]`: list of attached sensors with `name`, `model`, `roles` (`["slam", "localization", "obstacle"]`), `pose = { xyz = [...], rpy_deg = [...] }` relative to `base_link`, and `interface` (`kind`, `device`/`vendor`/`product`/`serial`/`port_path`/`baud`).

### `MOT_OUT_MAX` Speed-Limit Sizing

Keep `[limits]` in the vehicle profile below the steady-state speed the MCU reaches at `MOT_OUT_MAX` (default `0.3` in `wheeltec-4wd-diff.toml`). If Nav2 plans faster than the MCU's output cap, the controller observes less motion than commanded and overshoots turns or triggers oscillation recoveries.

## Sensor Classes & Sensor Models

### Sensor Classes

Sensor classes fix the ROS2 topic and message contract so Nav2 and localization backends remain independent of sensor hardware:

| Class | Topic | Message Type |
|---|---|---|
| `lidar_2d` | `/<name>/scan` | `sensor_msgs/LaserScan` |
| `depth_camera` | `/<name>/points` (+ depth/image topics under `/<name>/`) | `sensor_msgs/PointCloud2` |
| `lidar_3d`, `radar`, `dvl` | Reserved ([ADR-0029](../adr/0029-vehicle-profile-and-pluggable-navigation.md)) | — |

### Sensor Models (`bridge/vehkernel_bringup/sensors/<model>.toml`)

Each sensor model defines the ROS2 driver package, executable, parameter template, topic remappings, and `apt_deps`. Shipped models are:

- **`lslidar-n10p`**: configures `lidar_name = "N10_P"` at `460800` baud over `/dev/vk-front_lidar`.
- **`orbbec-astra-s`** (`2bc5:0402`): enables OpenNI2 RGB + structured-light IR depth (`enable_color = true`, `depth_registration = true`, `color_depth_synchronization = true` at `320x240@30fps`, `enable_ir = false` because OpenNI2 on the non-UVC Astra S cannot stream raw IR and color simultaneously).

To add a new sensor model or vehicle profile:
1. Create `bridge/vehkernel_bringup/sensors/<model>.toml` (`[sensor]` metadata, `apt_deps`, `[params]` template, `[remappings]`).
2. Pin non-apt drivers in [`bridge/vehkernel.repos`](../../bridge/vehkernel.repos).
3. Reference the model in `bridge/vehkernel_bringup/vehicles/<profile>.toml` and re-run `tools/setup/vk_setup.py --role companion --with-navigation --vehicle <profile> --build-bridge` to install `apt_deps`, update `99-vehkernel-sensors.rules`, and rebuild.

### Raspberry Pi 5 Hardware Notes

- **USB power budget**: running LSLiDAR N10P, Orbbec Astra S, and C50C V1.1 concurrently exceeds the unassisted per-port USB current budget on a Raspberry Pi 5. Use a powered USB hub or set `usb_max_current_enable=1` in `/boot/firmware/config.txt` with an official 27 W USB-PD supply ([Troubleshooting](../operations/troubleshooting.md#usb-over-current-change-on-raspberry-pi-5-with-lidar-and-depth-camera)).
- **Headless SSH USB permissions**: `99-vehkernel-sensors.rules` grants `GROUP="plugdev"` and `MODE="0660"` for USB sensors (`2bc5:0402`), because `TAG+="uaccess"` alone applies only to active local desktop seats and not headless SSH sessions.

## Localization Backends

Localization backends (`bridge/vehkernel_bringup/localization/<backend>.toml`) publish `map` -> `odom` (or `map` -> `icp_odom` -> `odom`) and `/map`:

- **`slam_toolbox`**: online 2D SLAM (`mode = "mapping"`) or pose-graph localization (`mode = "localization"`), consuming a `lidar_2d` sensor with the `slam` role.
- **`amcl`**: `nav2_map_server` + `nav2_amcl` on a saved 2D occupancy grid (`map.yaml`/`map.pgm`, including grids exported from `rtabmap`), consuming a `lidar_2d` sensor with the `localization` role.
- **`none`**: static `map` -> `odom` identity transform and empty map server (used for SITL and odometry-only dry-runs).
- **`rtabmap`**: primary 3D/2D SLAM and localization backend using the 3-DoF ICP + RGB-D pipeline below.

### `rtabmap` 3-DoF ICP + RGB-D Pipeline

Configured in [`bridge/vehkernel_bringup/localization/rtabmap.yaml`](../../bridge/vehkernel_bringup/localization/rtabmap.yaml):

1. **`rtabmap_odom/icp_odometry`**: runs Frame-to-Map (F2M) 2D Point-to-Plane ICP (`Reg/Strategy: "1"`, `Reg/Force3DoF: "true"`, `Icp/PointToPlane: "true"`) on `/<lidar>/scan` with scan deskewing (`deskewing: true`, `deskewing_slerp: true`), using wheel `odom` as initial guess (`guess_frame_id: odom`, `guess_min_translation: 0.005`, `guess_min_rotation: 0.005`) and `publish_tf: false` (publishes `/rtabmap/icp_odom`).
2. **`icp_odom_tf_broadcaster`**: publishes future-dated `icp_odom` -> `odom` at `20.0` Hz (`max_lookup_skew_sec: 0.025`), preserving the Bridge's `odom` -> `base_link` transform untouched. Under `rtabmap`, Nav2 switches `local_costmap` and `behavior_server` local frames to `icp_odom` so wheel slip or entanglement does not scroll the local costmap.
3. **`depth_range_filter` & `rtabmap_sync/rgbd_sync`**: when a `depth_camera` with the `obstacle` role is present, `depth_range_filter` clips depth to **`0.45–2.2` m** (`min_depth: 0.45`, `max_depth: 2.2`, `max_rate_hz: 10.0`) before `rgbd_sync` feeds `/rtabmap/rgbd_image` to `rtabmap`.
4. **`rtabmap`**: stays 3-DoF planar (`Reg/Force3DoF: "true"`, `RGBD/ForceOdom3DoF: "true"`, `Optimizer/GravitySigma: "0"`, `RGBD/NeighborLinkRefining: "false"` so 10 Hz F2M `icp_odometry` neighbor links are preserved). It fuses 2D LiDAR (`Grid/RangeMin: "0.25"`, **`Grid/RangeMax: "8.0"`**) and clipped RGB-D depth into a projected 2D `/map` (**`Grid/Sensor: "2"`**, **`Grid/3D: "false"`**, `Grid/CellSize: "0.05"`, `Grid/NoiseFilteringRadius: "0.10"`) while enabling RGB visual Bag-of-Words (BoW) loop closure and global relocalization (`Kp/MaxFeatures: "400"`, `Vis/MaxDepth: "2.2"`) with 360 deg LiDAR ICP transform verification (**`Reg/Strategy: "1"`**, `RGBD/ProximityAngle: "180"`, `Icp/RangeMin: "0.25"`). Without a `depth_camera`, `rtabmap` falls back to 2D LiDAR-only (`Grid/Sensor: "0"`, `Reg/Strategy: "1"`, `Kp/MaxFeatures: "-1"`).

## Costmaps, Planner, and Behaviors (`nav2_base.yaml`)

Defined in [`bridge/vehkernel_bringup/params/nav2_base.yaml`](../../bridge/vehkernel_bringup/params/nav2_base.yaml) and overlaid by `profile.py`:

- **`local_costmap`**:
  - 4 m x 4 m rolling window at `0.025` m resolution (`update_frequency: 5.0`, `publish_frequency: 2.0`), `global_frame: odom` (or `icp_odom` under `rtabmap`).
  - Uses polygon footprint with **`inflation_layer: enabled: false`** (via `profile.py` so local costmap cells represent binary `0 / 254` obstacles rather than inflated costs).
  - **`footprint_padding`**: **`0.0`** for `rpp` and `lqr` (since the physical `wheeltec-4wd-diff` polygon already includes a 10–25 mm margin), vs **`0.025`** for `mppi`.
  - **`inflation_radius: 0.65`** is retained in `nav2_base.yaml` so it exceeds `wheeltec-4wd-diff`'s `0.623` m padded circumscribed radius and MPPI's `computeCircumscribedCost` succeeds without error.
  - Enables `voxel_layer` when a `depth_camera` with the `obstacle` role is present for dynamic low-obstacle marking and clearing.
- **`global_costmap`**:
  - `0.05` m resolution (`update_frequency: 1.0`, `publish_frequency: 0.5`), `global_frame: map`.
  - **`footprint_padding: -0.04`** and **`voxel_layer: enabled: false`** (static 3D height features already live in `/map`, and `inflation_layer` with `inflation_radius: 0.70`, `cost_scaling_factor: 3.0` centers global paths down corridors).
- **Global Planner (`SmacPlannerHybrid`)**:
  - `motion_model_for_search: "REEDS_SHEPP"`, `angle_quantization_bins: 72`, `minimum_turning_radius: 0.30`, `reverse_penalty: 2.0`, `cost_penalty: 5.0`, with path smoothing enabled (`smooth_path: true`).
- **Recovery Behaviors (`behavior_server`)**:
  - Includes custom `vehkernel_nav_behaviors::EscapeObstacle` alongside `Spin`, `BackUp`, `DriveOnHeading`, `AssistedTeleop`, and `Wait`. `EscapeObstacle` probes clearance asymmetry (`max_turn_rad: 0.60`, `max_arc_dist: 0.40`, `reposition_dist: 0.30`) to escape tight obstacle traps when the primary controller cannot make forward progress.
