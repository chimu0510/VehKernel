# The companion computer's navigation stack is assembled from a TOML vehicle profile, with sensor models and localization backends as replaceable descriptors

Nav2, the localization and the sensor drivers run on the companion computer (ADR-0001, ADR-0003). One vehicle carries a 2D LiDAR and an RGB-D camera today; another carries a different LiDAR, a 3D LiDAR, a millimetre-wave radar or a DVL, and wants a different SLAM or localization algorithm. Changing any of these must mean changing the interface, the protocol and the driver of that one sensor, or the name of one backend, never the launch files, the Nav2 parameters or the code that wires them together. The Bridge already hides the MCU behind `/odom`, TF and `/cmd_vel` (ADR-0027); this ADR decides how the stack above it is put together.

A colcon package, `vehkernel_bringup` in `bridge/`, holds a profile loader, the descriptors described below, the Nav2 base parameters and the launch files. It reads one file per vehicle, the **vehicle profile**, and starts what the profile names.

**The vehicle profile** is a TOML file, as board definitions are (ADR-0011), validated in pure Python (zero external dependencies, matching `tools/generators/vkboard/` and `tools/generators/vkparams/`) before anything starts. It holds:

- The vehicle's footprint and its base speed and acceleration limits for Nav2.
- One `[[sensor]]` table per sensor: a name, a model, the interface settings (serial device and baud rate, IP address and port, or USB serial number), the mount pose from `base_link` (x, y, z in metres, roll, pitch, yaw in degrees, in forward-left-up as REP 103), and its roles (`slam`, `localization`, `obstacle`).
- `[localization]`: the backend and its mode (for example mapping or localization), and the map to load where the backend needs one.

The profiles shipped with the repository live in `bridge/vehkernel_bringup/vehicles/`; user-owned profiles live in `~/.config/vehkernel/vehicles/`. Passing a bare vehicle name (`vehicle:=<name>`) resolves `~/.config/vehkernel/vehicles/<name>.toml` before the shipped `vehicles/<name>.toml` (ADR-0030), so calibrated extrinsics written by `vehkernel_calibrate` take precedence without modifying the repository checkout; passing an explicit path (`vehicle:=<path>`) loads that file directly.

**Sensor classes** fix what every sensor of a kind publishes (topic and message type), so that Nav2 and the localization see the same thing whichever model sits on the vehicle. A sensor named `<name>` publishes in the frame `<name>_link`, or in frames under it that its driver publishes itself, such as a camera's optical frames:

| Class | Contract | First model |
|---|---|---|
| `lidar_2d` | `sensor_msgs/LaserScan` on `/<name>/scan` | LSLiDAR N10P |
| `depth_camera` | `sensor_msgs/PointCloud2` on `/<name>/points`, colour and depth images under `/<name>/` | Orbbec Astra S |
| `lidar_3d` | `sensor_msgs/PointCloud2` on `/<name>/points` | reserved |
| `radar` | `sensor_msgs/PointCloud2` on `/<name>/points`, with per-point velocity fields where the sensor has them | reserved |
| `dvl` | `geometry_msgs/TwistWithCovarianceStamped` on `/<name>/twist` | reserved |

QoS is fixed on the subscriber side: every consumer of a sensor topic (the localization backends, the costmap layers) subscribes with `SensorDataQoS` (best effort), which matches a driver publishing either best effort or reliable, so a vendor driver whose QoS cannot be changed still fits its class.

A reserved class is named so that profiles and descriptors are written the same way when it arrives; its contract is settled by the spec that adds its first model. A new class is a change to this ADR.

**Sensor models** are TOML descriptors in `bridge/vehkernel_bringup/sensors/<model>.toml`, one per model: the class, the interface kinds it accepts, the ROS2 package and the launch file or executable that runs its driver, a parameter template filled from the profile (`{device}`, `{baud}`, `{frame_id}`, `{name}`, ...), and the remappings that bring the driver's own topic names to the class contract. Adding a model is adding a descriptor and, where the driver is not in apt, a pinned source entry (below); no Python changes.

**Localization backends** are descriptors in `bridge/vehkernel_bringup/localization/<backend>.toml`: the sensor classes and roles a backend consumes, its modes, the launch file and parameter template for each mode, and what it publishes. Every backend publishes the TF `map` → `odom` and `/map`, and none publishes `odom` → `base_link`, which stays the Bridge's (ADR-0003). The first backends are `slam_toolbox` (modes `mapping` and `localization`, the default), `amcl` (with `nav2_map_server` and a saved map) and `none` (a static `map` → `odom` identity and a map file, for odometry-only navigation and CI). A backend that cannot be expressed as data, for example one that needs a node of our own, may name a Python launch function instead; that is the exception and its descriptor says so.

**What the loader generates** from the profile and the descriptors: a URDF for `robot_state_publisher` with `base_link` as the root link (`base_link` → `base_footprint` and `base_link` → `<name>_link` for each sensor at its mount pose, matching the Bridge's `odom` → `base_link` TF so `base_link` never has two parents); the driver nodes; the localization nodes; and a Nav2 parameter overlay on top of the shipped base parameters: the footprint, the speed limits, and one costmap observation source per sensor with the `obstacle` role (a `lidar_2d` into the obstacle layer, a `depth_camera`, `lidar_3d` or `radar` into the voxel layer). A user's own Nav2 parameters file, when given, is applied last and wins.

**The loader is plain Python**: `vehkernel_bringup.profile` loads, checks and resolves a profile with `tomllib` and pure-Python validation (no `jsonschema` dependency) and builds the generated URDF and parameter overlay as data, without importing ROS2, so pytest checks it in the development container as well as in the ROS2 image. The launch files only turn its result into launch actions.

**Drivers that are not in apt** are built from source in the companion computer's colcon workspace, pinned by commit in `bridge/vehkernel.repos` (vcstool's format, the ROS2 convention) and cloned by `vk_setup.py --role companion --with-navigation` (ADR-0028). They are not submodules under `external/` (ADR-0016): only a companion computer with that sensor needs them, they are ROS2 packages built by colcon against the ROS2 installed there, and a vendor SDK such as Orbbec's would otherwise be cloned with every checkout of the repository.

**Device names** come from udev: `vk_setup.py --role companion --vehicle <profile>` writes a rule per sensor from the profile, matching the USB serial number or path, that links a stable name such as `/dev/vk-front_lidar`. To preserve `tools/setup/`'s Python 3.10 floor (ADR-0028), `vk_setup.py` imports `tomllib` lazily inside the Ubuntu 24.04-only `--role companion --vehicle` path (raising `UsageError` on Python < 3.11). The profile names that link, never `/dev/ttyACMn`, whose numbers follow plug order and which several USB serial chips on one vehicle share.

## Considered Options

- **ROS2 YAML parameters and xacro for the vehicle and its sensors**: rejected. It is what ROS2 users know, but the choice of drivers and backends would then live in launch arguments and conditional launch logic spread over several files, with no schema to check them against; the TOML profile keeps one vehicle in one checked file, as the board definition keeps one board. The URDF is still generated, so RViz and other ROS2 tools see the usual robot description.
- **Python plugin classes per sensor model and per backend** (entry points): rejected as the default. Most models differ only in package, parameters and remappings, which a descriptor holds without code; a class per model would grow copies of the same launch code. A backend may still name a Python function when data cannot express it.
- **A fixed stack for the first vehicle** (N10P, Astra S and slam_toolbox written into the launch files): rejected by the maintainer. The next vehicle would need its own launch files, and switching algorithms would mean editing them.
- **Sensors on the MCU**: rejected (ADR-0001). The MCU keeps the vehicle's own estimation and safety; perception and its drivers live where ROS2 runs.
- **Nav2's own `nav2_bringup` launch files used as they are**: not adopted as the entry point. They take a parameters file and a map but know nothing of sensors or of choosing a backend; `vehkernel_bringup` includes Nav2's navigation launch file and supplies the generated parameters.

## Consequences

- A profile that names a model, a class, a backend or a role that does not exist, or a backend without a sensor it needs, fails before any node starts, with the file and the key.
- The topic contract of a class is an interface: changing it breaks every profile and descriptor of that class.
- Whether a pinned source driver still builds on the next ROS2 release is part of moving the Bridge to that release (ADR-0027).
- The Bridge stays a separate process, run by its own systemd unit or by the bringup's launch file when asked; navigation never talks to the MCU except through the Bridge.
