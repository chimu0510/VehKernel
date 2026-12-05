# Companion Networking & DDS Tuning

This guide is the single source of truth for cross-host ROS2 networking between the companion computer and an operator desktop over Wi-Fi or Ethernet, including CycloneDDS unicast configuration, kernel UDP buffers, profile switching with [`tools/setup/vk_net.py`](../../tools/setup/vk_net.py), and bandwidth management for RViz2 and Foxglove Studio.

## Quick Baseline Checks

Before tuning CycloneDDS, verify the four baseline requirements on both the companion computer and desktop:

1. **`ROS_DOMAIN_ID` matches on both machines** (unset defaults to `0`). Interactive shells read `~/.bashrc`, whereas `vehkernel-bridge.service` reads `~/.config/vehkernel/bridge.env` and non-interactive SSH shells do **not** source `~/.bashrc`.
   - When launching ROS2 commands manually on the companion computer over SSH, load `bridge.env` explicitly so your shell matches the Bridge service:
     ```bash
     set -a && source ~/.config/vehkernel/bridge.env && set +a
     ```
2. **Firewall (`ufw`) allows DDS UDP traffic** if enabled (`sudo ufw allow 7400:7500/udp`).
3. **Both hosts are on the same subnet** with AP/client isolation disabled if using Wi-Fi.
4. **Clocks are synchronized** ([Clock synchronization](companion-computer.md#clock-synchronization)); verify with `tools/setup/ntp_offset.py pool.ntp.org`. RViz2 drops TF and messages stamped too far from its own clock.

## Wi-Fi & Kernel Tuning

When monitoring or teleoperating over Wi-Fi, three host-level settings keep `/odom` and `/tf` steady with low latency (< 20 ms) and prevent CycloneDDS reliable-retransmission storms from saturating the link during SLAM mapping ([Troubleshooting](troubleshooting.md#rviz2-stutters-freezes-and-teleports-over-wi-fi)):

### 1. Disable Wi-Fi Power Save Permanently

Ubuntu on Raspberry Pi 5 and laptops enables `Power save: on` by default, buffering UDP frames during sleep intervals:

```bash
sudo iw dev wlan0 set power_save off
sudo tee /etc/NetworkManager/conf.d/wifi-powersave-off.conf << 'EOF'
[connection]
wifi.powersave = 2
EOF
sudo systemctl restart NetworkManager
```

Verify with `iw dev wlan0 get power_save` (expected: `Power save: off`). Apply the same `wifi-powersave-off.conf` on a desktop connecting over Wi-Fi or hosting a hotspot (using its wireless interface, e.g., `wlp7s0`). When hosting a laptop Wi-Fi hotspot, prefer 5 GHz (for example, channel 36) over congested 2.4 GHz:

```bash
nmcli connection modify <hotspot-name> 802-11-wireless.band a 802-11-wireless.channel 36
nmcli connection up <hotspot-name>
```

### 2. Raise Linux UDP Socket Buffers

The 208 KB kernel default drops fragmented ROS2 messages under load. Apply larger buffers on **both** the companion computer and desktop:

```bash
sudo tee /etc/sysctl.d/99-ros2-udp.conf << 'EOF'
net.core.rmem_max=16777216
net.core.rmem_default=8388608
net.core.wmem_max=16777216
net.core.wmem_default=8388608
EOF
sudo sysctl --system
```

### 3. Configure CycloneDDS Unicast & Anti-Storm Limits

Pinning the active interface (`<local-iface>`), setting `AllowMulticast=spdp` with explicit `<Peers>` (`<remote-peer-ip>`), and capping retransmit bursts forces topic traffic over Wi-Fi unicast and prevents fragmented `/map` or point-cloud retries from starving SSH:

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

Add the environment variables to `~/.bashrc` on **both** machines (using the same `ROS_DOMAIN_ID`):

```bash
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/.config/vehkernel/cyclonedds.xml
```

On the **companion computer**, also add them to `~/.config/vehkernel/bridge.env` (using an absolute path, not `$HOME`, because `systemd` `EnvironmentFile` does not expand variables) and restart the Bridge service:

```bash
# Inside ~/.config/vehkernel/bridge.env:
ROS_DOMAIN_ID=10
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
CYCLONEDDS_URI=file:///home/<user>/.config/vehkernel/cyclonedds.xml
```

```bash
systemctl --user restart vehkernel-bridge.service
```

> [!NOTE]
> Over non-interactive SSH, `systemctl --user` requires `export XDG_RUNTIME_DIR="/run/user/$(id -u)"`.

## Switching Networks (`vk_net.py`)

CycloneDDS binds its unicast UDP socket to the IP address active when each process starts and does **not** re-bind automatically when an IP changes. Moving between a router, Ethernet, or a laptop Wi-Fi hotspot without updating `cyclonedds.xml` and restarting `vehkernel-bridge.service` and `ros2 daemon` breaks both remote discovery and local TF lookups.

### Profile-Based Switching (Recommended)

Use [`tools/setup/vk_net.py`](../../tools/setup/vk_net.py) to manage per-network CycloneDDS XML profiles (`~/.config/vehkernel/networks/<name>.xml` symlinked to `~/.config/vehkernel/cyclonedds.xml`) and restart affected services automatically.

1. **One-time setup (on both desktop and companion computer)**:
   Copy the example configuration and fill in `default_role` (`desktop` or `companion`) and `[profiles.<name>]` entries (with `desktop_interface`, `desktop_ip`, `companion_interface`, `companion_ip`, and `companion_ssh`):
   ```bash
   cp tools/setup/cyclonedds/networks.toml.example ~/.config/vehkernel/networks.toml
   tools/setup/vk_net.py render
   ```
2. **Switch networks**:
   From the desktop, switch both the desktop and the companion computer in one command:
   ```bash
   tools/setup/vk_net.py use <profile> --sync-companion
   ```
   Or switch a single host explicitly or by auto-detecting from current IPv4 addresses:
   ```bash
   tools/setup/vk_net.py use <profile>
   tools/setup/vk_net.py auto
   ```
   Available flags on `use` and `auto`: `--config <path>`, `--config-dir <dir>`, `--role {desktop,companion}`, `--no-restart`, and `--sync-companion` (`desktop` role only).
3. **Inspect active profile**:
   ```bash
   tools/setup/vk_net.py list
   tools/setup/vk_net.py status
   ```
   Restart `rviz2` and any running launch files on both machines so every participant reloads `cyclonedds.xml`, then verify discovery on the desktop with `ros2 node list`.

### Manual Fallback

If not using `networks.toml`:

1. Find active interfaces and IPs on both machines (`ip -4 -brief addr`; for an Ubuntu hotspot on `10.42.0.0/24`, check `/var/lib/NetworkManager/dnsmasq-*.leases` or `ip neigh show dev <hotspot-iface>`).
2. Update `<NetworkInterface name="..."/>` and `<Peer address="..."/>` in `~/.config/vehkernel/cyclonedds.xml` on both hosts.
3. On the companion computer:
   ```bash
   export XDG_RUNTIME_DIR="/run/user/$(id -u)"
   systemctl --user restart vehkernel-bridge.service
   ros2 daemon stop && ros2 daemon start
   ss -ulnp | grep bridge   # confirm bound to new IP
   ```
   > If `systemctl --user restart` stalls because the old `bridge` process is retrying writes to a vanished IP, kill the old PID and run `systemctl --user start vehkernel-bridge.service`.
4. On the desktop:
   ```bash
   source ~/.bashrc && source /opt/ros/jazzy/setup.bash
   ros2 daemon stop && ros2 daemon start
   ```
5. Verify cross-host discovery on the desktop (`ros2 node list` and `ros2 topic list | grep -E "odom|imu|tf"` should list `/bridge`, `/odom`, `/imu/data`, and `/tf` within 1–2 seconds).

## Remote Visualization: Foxglove vs. RViz2 over Wi-Fi

- **RViz2 over DDS (`navigation.rviz`)**: `bridge/vehkernel_bringup/rviz/navigation.rviz` disables **Front Depth Cloud** (`/front_camera/points`, ~1.2 MB/frame) by default while on-board Nav2 obstacle avoidance continues locally. While mapping over Wi-Fi, also keep **Global Costmap**, **Local Costmap**, and `/cloud_map` disabled in RViz2 and subscribe only to `/map`, **Front LiDAR**, and **TF**. Inspect saved 3D maps offline after `save_map`.
- **Foxglove Bridge (`foxglove_bridge`)**: When enabled in `navigation.launch.py` (`foxglove:=true`, configured via [`bridge/vehkernel_bringup/params/foxglove_bridge.yaml`](../../bridge/vehkernel_bringup/params/foxglove_bridge.yaml)), Foxglove streams over WebSocket (`8765/tcp`) on demand for subscribed panels only, avoiding DDS multicast/retransmission overhead on lossy Wi-Fi links.
