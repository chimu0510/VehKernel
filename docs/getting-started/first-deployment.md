# First hardware deployment

This checklist walks end-to-end through bringing up a **C50C V1.1** board, an **Ubuntu 24.04 companion computer** (such as a Raspberry Pi 5), and an **Ubuntu 24.04 desktop machine** from bare machines to live RViz2 telemetry and a first safe drive check. Each stage gives the essential commands and links to the canonical reference guide for details.

```mermaid
flowchart LR
    s1["1. Provision\nvk_setup.py"] --> s2["2. Build\nc50c-v1_1"]
    s2 --> s3["3. Initial Flash\nnew-board + backup"]
    s3 --> s4["4. Companion Service\nudev + bridge.env + systemd"]
    s4 --> s5["5. Guided Calibration\nvk_calibrate L0-L3"]
    s5 --> s6["6. Zero-Sudo Updates\ndeploy.py update"]
    s6 --> s7["7. RViz2 & Drive\nsafe lifted test"]
```

> [!NOTE]
> Run `tools/setup/vk_setup.py --check` on any machine to verify prerequisites after any step ([Environment setup](setup.md)).

## Stage 1: Provision machines

1. **Development host** (Ubuntu 24.04, `amd64` or `arm64`): clone with submodules, install `dev` and `flash` roles, re-login for group changes (`docker`, `dialout`, `plugdev`), and verify ([Environment setup](setup.md#development-host-builds-sitl-tests-and-flashing)):
   ```bash
   git clone --recurse-submodules https://github.com/chimu0510/VehKernel.git
   cd VehKernel
   tools/setup/vk_setup.py --role dev --role flash
   # Log out and back in, then verify:
   tools/setup/vk_setup.py --role dev --role flash --check
   ```

2. **Companion computer** (Ubuntu 24.04, e.g., Raspberry Pi 5): ensure SSH key auth works, clone the repo (submodules not needed for the Bridge), install ROS2 Jazzy + Bridge + user service (add `--with-navigation` if running `vk_calibrate` or navigation), re-login for `dialout`, and verify ([Environment setup](setup.md#companion-computer-ubuntu-2404)):
   ```bash
   mkdir -p ~/vk_ws/src
   git clone https://github.com/chimu0510/VehKernel.git ~/vk_ws/src/VehKernel
   ~/vk_ws/src/VehKernel/tools/setup/vk_setup.py --role companion --yes \
       --workspace ~/vk_ws --with-navigation --build-bridge --install-bridge-service
   # Log out and back in, then verify:
   ~/vk_ws/src/VehKernel/tools/setup/vk_setup.py --role companion \
       --workspace ~/vk_ws --with-navigation --build-bridge --install-bridge-service --check
   ```

3. **Desktop machine** (Ubuntu 24.04 running RViz2 and teleoperation; can be the same host as step 1):
   ```bash
   tools/setup/vk_setup.py --role desktop --yes
   tools/setup/vk_setup.py --role desktop --check
   ```

4. **Synchronize clocks** between the companion computer and desktop machine so ROS2 timestamps agree within a few milliseconds ([Clock synchronization](../operations/companion-computer.md#clock-synchronization)):
   ```bash
   tools/setup/ntp_offset.py pool.ntp.org
   ssh user@companion python3 - pool.ntp.org < tools/setup/ntp_offset.py
   ```

## Stage 2: Build C50C firmware and Host Tools Bundle

On the **development host**, configure and build the C50C V1.1 firmware inside `vk` ([Building](../dev/building.md)); the `bundle` target runs automatically with the default build:

```bash
vk cmake --preset c50c-v1_1
vk cmake --build --preset c50c-v1_1
```

This writes firmware images under `build/c50c-v1_1/app/` (`vehkernel.apj`, `vehkernel_with_bl.hex`, `vehkernel.elf`) and packages `build/c50c-v1_1/vehkernel-c50c-v1_1-<commit>.tar.gz`.

## Stage 3: Initial board flash and vendor backup

Flash a fresh C50C V1.1 once over **`SERIAL2` (the one-key download port)** using `new-board` to back up the vendor Flash, erase the chip, and install the Vehkernel bootloader + firmware ([Flashing](../operations/flashing.md#a-new-board-new-board)). Always place `--backup` outside both the repo root and the unpacked bundle directory (see [Backup placement rules](../operations/flashing.md#a-new-board-new-board)).

```bash
# Option A: C50C SERIAL2 plugged directly into the development host
tools/flash/flash_serial.py --port /dev/ttyACM0 new-board --backup ~/c50c_v1_1_flash.bin

# Option B: C50C SERIAL2 wired to the companion computer (../ writes to ~/vehkernel/)
tools/flash/deploy.py user@companion --port /dev/ttyACM0 new-board --backup ../c50c_v1_1_flash.bin
```

Confirm the Link is live over `SERIAL1` or `SERIAL2` ([Link monitor](../operations/link-monitor.md#checks)):

```bash
tools/link/link_monitor.py --serial /dev/ttyACM0 \
    --msg-dir build/c50c-v1_1/generated/schema/python \
    --check --duration 5 --expect-rate imu_sample:0=200
```

*(Omit `--msg-dir` when running inside an unpacked Host Tools Bundle on the companion computer.)*

## Stage 4: Enable the Companion ROS2 Bridge service

On the **companion computer**, pin the two CH9102F serial ports (`SERIAL1` and `SERIAL2`) by physical USB port, configure `~/.config/vehkernel/bridge.env`, and enable `vehkernel-bridge.service`:

1. **Pin serial devices in `/etc/udev/rules.d/99-vehkernel.rules`:** Inspect `ls -l /dev/serial/by-path/` (confirming `mcu_link` vs download port with `link_monitor.py --check`), uncomment the `ENV{ID_PATH}` / `KERNELS` rules for `/dev/vehkernel-link` and `/dev/vehkernel-download`, and reload udev ([C50C V1.1 serial ports](../boards/c50c-v1_1.md#serial-ports), [Udev rules](setup.md#udev-rules-99-vehkernelrules)).
2. **Verify `~/.config/vehkernel/bridge.env`:** Ensure `VK_BRIDGE_WORKSPACE` (absolute path, no `~`), `VK_BRIDGE_DEVICE=/dev/vehkernel-link`, `VK_BRIDGE_BAUD=921600`, and `ROS_DOMAIN_ID` match your desktop ([Running the Bridge as a user service](../operations/ros2-bridge.md#running-the-bridge-as-a-user-service)).
3. **Start and verify the service:**
   ```bash
   systemctl --user enable --now vehkernel-bridge.service
   journalctl --user -u vehkernel-bridge.service -n 30
   ```
   Confirm the log reports `handshake done`, `no topic's schema hash differs`, and `time synchronization`.

## Stage 5: Configure vehicle geometry and guided calibration

On the **companion computer**, source ROS2, the colcon workspace, and `bridge.env` (so `vk_calibrate` and `ROS_DOMAIN_ID` resolve), then run the dependency-locked calibrator ([Vehicle calibration](../operations/calibration.md)):

```bash
source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
set -a && source ~/.config/vehkernel/bridge.env && set +a
ros2 run vehkernel_calibrate vk_calibrate --transport ros2 --vehicle wheeltec-4wd-diff
```

*(For MCU-only bench calibration without the Bridge running, use `vk_calibrate --transport direct --serial /dev/vehkernel-link` after sourcing ROS2 and `~/vk_ws/install/setup.bash`.)*

Complete the stages in dependency order:
1. **L0 (`board_orientation`, `frame_geometry`)**: set `SENS_BOARD_ROT`, `FRAME_TYPE`, `WHL_RADIUS`, `WHL_TRACK`, and `MOTn_CPR`; power-cycle/reboot the MCU so `reboot_required` geometry parameters take effect.
2. **L1 (`gyro_bias`, `accel_6face`, `mag_3d`, `radio_rc`)**: calibrate gyro, 6-face accelerometer, 3D magnetometer, and RC bounds.
3. **L2 (`board_alignment`, `motor_id`)**: measure fine board-to-body trim (`SENS_TRIM_*`) and bind motor/encoder channels and polarities (`MOTn_REV`, `MOTn_ENC_CH`, `MOTn_ENC_REV`).
4. **L3 (`rgbd_tilt_height`, `lidar_orientation`, `rgbd_yaw`)**: with `sensors.launch.py` or `navigation.launch.py` running, calibrate camera/LiDAR extrinsics into `~/.config/vehkernel/vehicles/<vehicle>.toml` and restart the launch file so `/tf_static` updates.

## Stage 6: Ongoing zero-sudo firmware updates

Deploy subsequent firmware builds from the **development host** in one command without `sudo`, preserving stored parameters ([Flashing](../operations/flashing.md#from-the-development-host-in-one-command)):

```bash
tools/flash/deploy.py --preset c50c-v1_1 user@companion --port /dev/vehkernel-download update
```

`deploy.py` uploads the newest archive in `build/c50c-v1_1/`, stops `vehkernel-bridge.service`, flashes `app/vehkernel.apj`, verifies the booted git commit over the Link, and restarts `vehkernel-bridge.service`.

## Stage 7: Desktop visualization and first safe drive check

On the **desktop machine** (with matching `ROS_DOMAIN_ID` and `ufw` allowing UDP `7400:7500` if active):

1. **Confirm ROS2 discovery and open RViz2** ([Viewing in RViz](../operations/ros2-bridge.md#viewing-in-rviz)):
   ```bash
   echo ${ROS_DOMAIN_ID:-0}
   ros2 topic list
   ```
   `--role desktop` does not clone the repository; either copy `bridge/vehkernel_bridge/rviz/bridge.rviz` from your development host or companion computer and run `rviz2 -d /path/to/bridge.rviz`, or launch `rviz2` directly and add `TF` / `Odometry` displays. Tilt and yaw the vehicle by hand and verify `base_link` axes follow smoothly (red forward, green left, blue up).

2. **Run a lifted safe drive check:**

> [!WARNING]
> **Lift all wheels completely off the ground before arming for the first time.** Confirm `MOT_OUT_MAX` is kept low (the default `0.3` caps output at 30 % duty) and keep a physical power cutoff or Emergency Stop ready. Verify motor-to-encoder direction with `bringup motors` first ([Motor bring-up](../operations/driving.md#motor-bring-up)).

   On the companion computer (with `~/vk_ws/install/setup.bash` sourced), switch to `COMPANION`, arm, command a gentle forward velocity, and disarm ([Driving](../operations/ros2-bridge.md#driving)):
   ```bash
   source /opt/ros/jazzy/setup.bash && source ~/vk_ws/install/setup.bash
   ros2 service call /vehkernel/set_mode vehkernel_msgs/srv/SetMode "{mode_name: COMPANION}"
   ros2 service call /vehkernel/arm std_srvs/srv/SetBool "{data: true}"
   ros2 topic pub -r 10 --times 20 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.2}}}"
   ros2 service call /vehkernel/arm std_srvs/srv/SetBool "{data: false}"
   ```
   Verify every wheel spins forward and `/odom` advances along `base_link` +x. If a wheel spins backward, disarm and flip both `MOTn_REV` and `MOTn_ENC_REV` ([Vehicle description](../operations/driving.md#vehicle-description)).

## Next steps

- [Autonomous navigation](../operations/navigation.md) — sensor bring-up, SLAM mapping, localization, Nav2, and [Companion networking](../operations/companion-networking.md) for smooth remote RViz2.
- [Vehicle calibration](../operations/calibration.md) — full L0–L3 guided calibration, Floor/Bench motor ID, and `COM_ARM_CHECK` enforcement.
- [Driving the wheels](../operations/driving.md) — motor bring-up, yaw-rate tuning, and USB gamepad takeover in `MANUAL`.
- [ROS2 Bridge](../operations/ros2-bridge.md) — launch arguments, `teleop_twist_keyboard`, and Bridge topics/services.
- [Troubleshooting](../operations/troubleshooting.md) — symptom-to-fix index when a check fails.
