# Spec 0018: Nav2 on the companion computer, with pluggable sensors and localization

**Status**: done. Issue: [#224](https://github.com/chimu0510/VehKernel/issues/224); tickets #225 to #231, hardware check recorded in #231.

This spec is done and no longer edited; later decisions live in the ADRs and the code, which win where they differ.

## Problem Statement

The Bridge gives ROS2 `/odom`, the TF `odom` → `base_link`, `/imu/data` and `/cmd_vel` in `COMPANION` (spec 0015), and a companion computer can be set up and kept running with one tool (spec 0017). But the vehicle cannot navigate:

- **Nothing on the companion computer plans or follows a path.** Nav2 is not installed, configured or launched by anything in the repository; the only way to move in `COMPANION` is `teleop_twist_keyboard`.
- **The vehicle sees nothing.** Its LSLiDAR N10P and Orbbec Astra S have no driver on the Raspberry Pi 5 and no place in the TF tree, so there is no map, no localization and no obstacle in any costmap.
- **A fixed stack would not survive the next vehicle.** The maintainer's vehicles will carry other 2D LiDARs, depth cameras, 3D LiDARs, millimetre-wave radars and DVLs, and will want other SLAM and localization algorithms. Launch files written for one LiDAR and slam_toolbox would be copied and edited for each.

ADR-0001 and ADR-0003 already put navigation on the companion computer and connect Nav2 to the Bridge's topics. ADR-0029 decides how the stack is put together: a TOML vehicle profile, sensor classes with fixed topic contracts, and sensor models and localization backends as descriptors.

## Solution

Deliver the eighteenth milestone: **a `vehkernel_bringup` package that starts the sensor drivers, the localization and Nav2 from one vehicle profile, with the LSLiDAR N10P, the Orbbec Astra S, slam_toolbox, AMCL and odometry-only navigation as the first descriptors**. Afterwards:

- `ros2 launch vehkernel_bringup navigation.launch.py vehicle:=wheeltec-4wd-diff` on the Raspberry Pi 5 starts `robot_state_publisher`, both sensor drivers, slam_toolbox and Nav2; the Bridge runs from its systemd unit or from the same launch with `bridge:=true`.
- An operator drives the vehicle with `teleop_twist_keyboard --ros-args -p stamped:=true` (matching the Bridge's default `TwistStamped` `/cmd_vel`) to build a map, saves it, restarts in localization mode, and sends goals from RViz2 on the desktop; Nav2 drives around obstacles seen by the LiDAR and by the camera.
- Changing the LiDAR model, the camera model or the localization backend is an edit to the profile, plus a descriptor when the model is new.
- CI runs SITL, the Bridge and Nav2 with the odometry-only backend and an empty map, and checks that a goal is reached.

## User Stories

1. As a vehicle operator, I want one launch command and one profile to start the sensors, the localization and Nav2 on the companion computer, so that I bring up navigation without assembling launch files.
2. As a vehicle operator, I want to build a map by driving with `teleop_twist_keyboard` (`stamped:=true`) and save it under a name, so that I can navigate in it later.
3. As a vehicle operator, I want to load a saved map and localize in it, so that navigation starts where I left it.
4. As a vehicle operator, I want to send a goal from RViz2 on my desktop and see the vehicle drive there around obstacles, so that the vehicle navigates autonomously.
5. As a vehicle operator, I want obstacles below or above the LiDAR's plane seen by the depth camera to stop or divert the vehicle, so that a table or a step does not get hit.
6. As a vehicle operator, I want the remote control to take over during navigation, and a lost Bridge or Link to stop and disarm the vehicle as before, so that Nav2 never weakens the safety the MCU gives.
7. As a vehicle integrator, I want to swap the LiDAR or the camera for another model by changing its model, interface and pose in the profile, so that I do not touch launch files or Nav2 parameters.
8. As a vehicle integrator, I want to add support for a new sensor model by writing one descriptor, so that a driver from the vendor or apt plugs in without Python changes.
9. As a vehicle integrator, I want to choose the localization backend and its mode in the profile, slam_toolbox by default, AMCL or none, so that I can compare algorithms on the same vehicle.
10. As a vehicle integrator, I want a mistake in the profile (an unknown model, a missing sensor a backend needs, a bad pose) reported with the file and key before anything starts, so that I do not debug half-started launches.
11. As a vehicle integrator, I want each sensor's device to have a stable name, so that plug order and identical USB serial chips do not swap the LiDAR and the board's Link.
12. As a vehicle integrator, I want `vk_setup.py` to install Nav2, slam_toolbox and the pinned source drivers and check them, so that a fresh Raspberry Pi 5 gets the whole stack with one command.
13. As a ROS2 developer, I want every sensor to publish on its class's topic in its own frame under `base_link`, so that my own nodes find them the same way on every vehicle.
14. As a developer, I want CI to drive SITL to a goal through the Bridge and Nav2, so that a change to the firmware, the Bridge or the bringup cannot break navigation unnoticed.
15. As a developer, I want the profile loader tested without ROS2, so that its checks run in the development container and fail fast.

## Implementation Decisions

- **Package**: `bridge/vehkernel_bringup`, an `ament_python` colcon package beside `vehkernel_bridge` and `vehkernel_msgs` (ADR-0027, ADR-0029):
  - `vehkernel_bringup/profile.py`: load, check and resolve a profile with `tomllib`; no ROS2 imports. Output: the resolved sensors with their driver launch data, the resolved backend, the URDF as a string, and the Nav2 parameter overlay as a dictionary.
  - `vehicles/`: `wheeltec-4wd-diff.toml` (the maintainer's vehicle, with the N10P and the Astra S, `slam_toolbox` in `mapping` mode) and `sitl.toml` (no sensors, backend `none`, an empty map).
  - `sensors/`: `lslidar-n10p.toml`, `orbbec-astra-s.toml`.
  - `localization/`: `slam_toolbox.toml`, `amcl.toml`, `none.toml`, with their parameter files.
  - `maps/empty.yaml` and `maps/empty.pgm` (annotated in `REUSE.toml` so `reuse_lint` passes), for `none` and CI.
  - `params/nav2_base.yaml` and `params/navigate_to_pose.xml`: the base Nav2 parameters and navigate-to-pose behavior tree.
  - `launch/`: `description.launch.py` (URDF with `base_link` as root: `base_link` → `base_footprint` and `base_link` → `<name>_link`, matching `vehkernel_bridge`'s `odom` → `base_link`, published by `robot_state_publisher`), `sensors.launch.py`, `localization.launch.py`, `navigation.launch.py` (all of them, Nav2, and the Bridge when `bridge:=true`).
- **Profile format** (ADR-0029): top-level `name`, `[footprint]` (a polygon or a radius, metres), `[limits]` (maximum forward and reverse speed, yaw rate, accelerations), `[[sensor]]` (name, model, interface table, `pose = { xyz = [..], rpy_deg = [..] }`, `roles`), `[localization]` (`backend`, `mode`, `map`). `vehkernel_bringup/profile.py` validates both structure/types and cross-checks (a known model, an interface the model accepts, a backend's required classes and roles present, unique sensor names) in pure Python with zero external dependencies (no `jsonschema`), matching `tools/generators/vkboard/` and `tools/generators/vkparams/` (ADR-0011).
- **Speed limits and `COMPANION`'s output cap**: the default limits in `wheeltec-4wd-diff.toml` stay below what `MOT_OUT_MAX` 0.3 allows on this vehicle, so that Nav2 does not plan at speeds the MCU caps (ADR-0005); the guide explains how the two relate.
- **Sensor models**:
  - `lslidar-n10p`: class `lidar_2d`, interface `serial` (a stable device link, `460800` baud selected by `lidar_name = "N10_P"` in #225), `chimu0510/Lslidar_ROS2_driver` (`jazzy-n10p` fork of `Lslidar/Lslidar_ROS2_driver` `M10P/N10P` fixing dual-echo `LaserScan` geometry and adding fixed `scan_size = 528` for `slam_toolbox`) from source, pinned in `bridge/vehkernel.repos`.
  - `orbbec-astra-s`: class `depth_camera`, interface `usb` (`2bc5:0402`, serial number optional), `chimu0510/ros2_astra_camera` (`jazzy` fork of `orbbec/ros2_astra_camera` with ROS2 Jazzy header/callback fixes, single-parent static TF, and `point_cloud_fps` throttling) from source, pinned in `bridge/vehkernel.repos`; depth at `320×240` (`point_cloud_fps = 5.0`, `sensor_data` QoS, `/tf_static`) and `enable_color: false` (Astra S `2bc5:0402` is depth-only).
  - The first ticket (#225) confirmed both drivers on the Raspberry Pi 5 on Jazzy arm64 (with a powered USB hub to stay within USB current limits) and recorded the pinned repositories, commits, parameters, and remappings. A driver that turns out to need a fork or a patch is pinned as that fork, never edited in the workspace.
- **Localization backends**:
  - `slam_toolbox` (default): `mapping` runs `async_slam_toolbox_node` online; `localization` runs its localization mode on a serialized map. Consumes one `lidar_2d` with the `slam` role.
  - `amcl`: `nav2_map_server` with a saved map and `nav2_amcl`, activated by `nav2_lifecycle_manager` (`autostart: true`). Consumes one `lidar_2d` with the `localization` role.
  - `none`: a static `map` → `odom` identity and `nav2_map_server` with the profile's map (the empty map by default), activated by `nav2_lifecycle_manager` (`autostart: true`). Consumes nothing.
  - **Maps** live under `~/.local/share/vehkernel/maps/<name>/` on the companion computer: `ros2 run vehkernel_bringup save_map <name>` writes both slam_toolbox's serialized map and the occupancy grid (`nav2_map_saver`), so either backend can load it.
- **Nav2**: Nav2's own `navigation_launch.py` included with the base parameters plus the generated overlay, with `use_sim_time: false` on both hardware and SITL (SITL and the Bridge use host wall-clock timestamps with no `/clock` topic). Base choices for a differential and skid-steer vehicle on a Raspberry Pi 5: Regulated Pure Pursuit as the controller, NavFn as the planner, `enable_stamped_cmd_vel: true` across the entire `cmd_vel` chain (`controller_server`, `behavior_server`, `velocity_smoother`) so `/cmd_vel` publishes `TwistStamped` (the Bridge's default, ADR-0027), the controller and the velocity smoother at 20 Hz or more, so that the gap between `/cmd_vel` messages stays well below the Bridge's 0.25 s `cmd_vel_timeout`, local costmap a rolling window in `odom`, global costmap in `map` with the static layer. The overlay adds the footprint, the limits, and the observation sources: each `lidar_2d` with the `obstacle` role in the obstacle layer, each `depth_camera` with the `obstacle` role in the voxel layer, every observation source subscribing with `SensorDataQoS` (best effort), which matches a driver publishing either best effort or reliable (ADR-0029).
- **Arming and takeover stay with the operator**: navigation does not arm the vehicle or request `COMPANION`; the operator does it with the Bridge's services (spec 0015), and Nav2's velocity commands do nothing until then. When the remote control takes over in `MANUAL` or the vehicle disarms, the MCU drops Bridge setpoints immediately (ADR-0005), and the operator cancels any active Nav2 goal in RViz2 before returning to `COMPANION` (automatic goal cancellation on `/vehkernel/vehicle_status` change is deferred to a later spec). The guide's bring-up order says so.
- **Device names**: `vk_setup.py --role companion --vehicle <profile>` writes one udev rule per sensor with a `serial` or `usb` interface from its USB vendor, product and serial number or port path, linking `/dev/vk-<name>`; the profile names that link. To keep `tools/setup/` passing on Python 3.10 CI (`host-tools-py310`, ADR-0028), `vk_setup.py` imports `tomllib` lazily inside the Ubuntu 24.04-only `--role companion --vehicle` path (raising `UsageError` on Python < 3.11). The C50C's Link keeps its own rule (ADR-0028).
- **Setup** (ADR-0028): `vk_setup.py --role companion --with-navigation` installs Nav2, slam_toolbox, `robot_state_publisher`, `nav2_map_server`, `nav2_amcl` and vcstool from apt, imports `bridge/vehkernel.repos` into the workspace, installs the drivers' own udev rules where they ship them, and builds `vehkernel_bringup` and the drivers; `--check` reports each. `--role desktop` adds the Nav2 RViz2 plugins (`ros-jazzy-nav2-rviz-plugins`).
- **CI and domain docs**: the `bridge` job (ADR-0027) also builds `vehkernel_bringup`, runs the loader's pytest, and runs the L5 Nav2 test below, on amd64 and arm64. The loader's pytest also runs in the development container's job. Nav2's apt packages are installed in the job; how they are pinned (ADR-0016) is settled in the CI ticket and recorded in ADR-0016 and ADR-0027. Across the milestone, update `GLOSSARY.md` (`Vehicle Profile`, `Sensor Class`, `Sensor Model`, `Localization Backend`) and update `ADR-0016`, `ADR-0018`, `ADR-0027`, and `ADR-0028` in place.

## Testing Decisions

- **Seam A: the profile loader (L1, pytest, no ROS2).** Every shipped profile loads; each error case reports its file and key (unknown model, wrong interface for a model, backend without its sensor, duplicate name, bad pose); the URDF has one link per sensor at its pose, with the angles converted correctly; the overlay has the footprint, the limits and one observation source per `obstacle` sensor in the right layer; a user parameters file wins over the overlay.
- **Seam B: descriptors (L1).** Every descriptor in `sensors/` and `localization/` parses and names a class or classes that exist; every source-built package named by a sensor descriptor is in `bridge/vehkernel.repos`.
- **Seam C: launch files (L5, launch_testing).** `description.launch.py` with `sitl.toml` (`use_sim_time:=false`) publishes the static TFs (`base_link` → `base_footprint`); `localization.launch.py` with backend `none` publishes `map` → `odom` and `/map` via `nav2_lifecycle_manager`.
- **Seam D: SITL, the Bridge and Nav2 (L5, launch_testing).** SITL with the built-in simulator, the Bridge on UDP, `navigation.launch.py` with `sitl.toml` (`use_sim_time:=false`): arm and request `COMPANION` through the Bridge's services, send a `NavigateToPose` goal about 1 m ahead and to the side, check the action succeeds within a time limit and `/odom` ends within Nav2's goal tolerance; cancel a goal and check the vehicle stops and stays armed. This is the Nav2 test ADR-0018 waits for.
- **Seam E: hardware (L4, manual, `ready-for-human`).** On the maintainer's Raspberry Pi 5 with the C50C V1.1, the N10P and the Astra S, set up with `vk_setup.py` from a fresh workspace: both sensors publish on their contract topics at their rates; the TF tree and the sensor data line up in RViz2 when the vehicle faces a wall; a map of a room built with `teleop_twist_keyboard --ros-args -p stamped:=true` and saved; restarted in localization mode on that map and with `amcl`; goals from RViz2 reached around an obstacle the LiDAR sees and around one only the camera sees; the remote control takes over mid-goal (operator cancels the goal before returning to `COMPANION`); unplugging the Bridge's Link stops and disarms; the Raspberry Pi 5's CPU load and temperature while navigating noted. Results are recorded on the ticket without maps, coordinates or images of the site (the repository is public).
- **Prior art**: `bridge/vehkernel_bridge/test/test_sitl_bridge.py` for SITL and the Bridge under launch_testing; the board definition's pure-Python validator and checks for the profile's; `tools/setup/vk_setup.py`'s companion role for setup and `--check`.

## Out of Scope

- Sensor classes `lidar_3d`, `radar` and `dvl` beyond their reserved names in ADR-0029, and models other than the N10P and the Astra S.
- Localization backends other than `slam_toolbox`, `amcl` and `none` (Cartographer, RTAB-Map, visual SLAM), and fusing the IMU or VIO with `robot_localization` or the external estimator (ADR-0014).
- Simulated sensors in SITL or Gazebo; CI navigates on an empty map only.
- Nav2's collision monitor, docking, waypoint following and keepout zones; the defaults stay off and a later spec may turn them on.
- Arming or requesting `COMPANION` from navigation, any behaviour tree that does, and automatic Nav2 goal cancellation on `/vehkernel/vehicle_status` mode or disarm changes.
- A systemd unit for navigation; it starts from a launch command until a later spec needs it at boot.
- Changes to the firmware, the Link protocol or the Bridge's topics, apart from what the CI test finds broken.
- ROS2 releases other than Jazzy (ADR-0027).

## Further Notes

- The N10P enumerates as a USB serial device beside the C50C's two CH9102F Links, so `/dev/ttyACMn` numbers move with plug order; the stable links of the device-names decision are what keep the Bridge and the LiDAR apart.
- The Astra S is an older OpenNI-protocol camera; Orbbec's current ROS2 wrapper for its newer cameras does not list it, so the driver survey may end on Orbbec's legacy branch or a maintained fork. That is why it comes first.
- Maps of the maintainer's site stay on the companion computer and are not committed or attached to issues.
