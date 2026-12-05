# Companion computer

A companion computer, such as a Raspberry Pi 5 or an NVIDIA Jetson, runs vehicle applications (like ROS2) and talks to Vehkernel over a Link (ADR-0001, ADR-0002). Companion computers are usually `arm64` Linux systems and need not build firmware: no CMake, no development container.

To monitor, configure, log, and flash the board from the companion computer, each firmware build produces an architecture-independent **Host Tools Bundle** (ADR-0026, spec 0014).

## The Host Tools Bundle

The host tools (`tools/link/link_monitor.py`, log utilities in `tools/log/`, `tools/flash/flash_serial.py`, and setup utilities in `tools/setup/` including `vk_setup.py`, `ntp_offset.py`, udev rules, and user `systemd` templates) are pure Python scripts requiring only Python 3.10+ and `pyserial` ([ADR-0026](../adr/0026-host-tools-bundle.md), [ADR-0028](../adr/0028-host-environment-setup.md)). Each bundle pairs them with build outputs:
- Generated Python message decoders (`generated/schema/python/vkmsg.py`)
- Parameter metadata (`generated/params/params.json`)
- Board Flash layout (`generated/board/board.json`) and firmware images (`app/vehkernel.bin`, `vehkernel.apj`, `vehkernel.elf`, `vehkernel.hex`, `vehkernel_with_bl.hex`)
- `manifest.json` recording the preset, board, git commit, protocol version, parameter set hash, and minimum Python version

### Prerequisites and serial permissions

Bundled tools support Python 3.10 or newer (standard on Ubuntu 22.04/24.04 LTS, Debian 12 / Raspberry Pi OS, and JetPack 6).

On Ubuntu 24.04 or Debian 12 / Raspberry Pi OS, install and verify serial packages, `dialout` group membership, [`tools/setup/udev/99-vehkernel.rules`](../../tools/setup/udev/99-vehkernel.rules), and `ModemManager`/`brltty` mitigation directly from an unpacked Host Tools Bundle (no git checkout required for `--role flash`, or `--role companion` without `--build-bridge`; [Environment setup](../getting-started/setup.md)):

```bash
# Ubuntu 24.04 companion (serial + ROS2 Jazzy prerequisites; omit --build-bridge in a bundle):
tools/setup/vk_setup.py --role companion --dry-run
tools/setup/vk_setup.py --role companion
tools/setup/vk_setup.py --role companion --check

# Ubuntu 24.04 or Debian 12 / Raspberry Pi OS (host tools and flashing only):
tools/setup/vk_setup.py --role flash --dry-run
tools/setup/vk_setup.py --role flash
tools/setup/vk_setup.py --role flash --check
```

Building the ROS2 Bridge with `--build-bridge` requires a git checkout (or `--repo-dir <checkout>`), not an unpacked bundle, because the Bridge packages live under `bridge/` ([ROS2 Bridge](ros2-bridge.md#building-the-bridge)). Log out and back in after adding your user to `dialout`.

For one-command remote deployment from a development host with [`tools/flash/deploy.py`](../../tools/flash/deploy.py), ensure `openssh-server` is running on the companion computer and SSH key authentication works without password prompts.

## Getting a bundle

- **From CI:** Download the `bundles` artifact (`vehkernel-<preset>-<commit>.tar.gz`) matching your firmware commit from the `build` job.
- **From a development build:** Building any board preset or `sitl` in `vk` automatically writes `build/<preset>/bundle/` and `build/<preset>/vehkernel-<preset>-<commit>.tar.gz`:
  ```bash
  vk cmake --build --preset c50c-v1_1
  scp build/c50c-v1_1/vehkernel-c50c-v1_1-*.tar.gz user@companion:~/
  ```
  To copy the bundle and flash the board in one step, run `tools/flash/deploy.py user@companion` on the development host instead ([Flashing](flashing.md#from-the-development-host-in-one-command)).

## Unpacking and running

Unpack the archive on the companion computer:

```bash
tar -xzf vehkernel-c50c-v1_1-*.tar.gz
cd vehkernel-c50c-v1_1-*
```

When run from inside an unpacked bundle, `link_monitor.py`, `flash_serial.py`, and log tools automatically locate `manifest.json` two levels above their directories and default `--msg-dir`, `--param-meta`, and `--build` to the bundle itself:

- **Link monitor, checks, and parameters:** See [Link monitor](link-monitor.md) (`tools/link/link_monitor.py --serial /dev/ttyACM0`, `--check`, `param list/get/set`).
- **Recording and inspecting logs:** See [Logging](logging.md) (`link_monitor.py ... record drive.ulg`) and [Vehicle calibration](calibration.md) (`tools/log/mag_cal.py`). Native `vehkernel-replay` (`replay.py`) runs on the development host.
- **Flashing firmware:** See [Flashing](flashing.md) (`tools/flash/flash_serial.py update` or `new-board`).

## Clock synchronization

The companion computer's clock and the development host's must agree before ROS2 runs across both or logs are compared. The Bridge stamps every output with the MCU's sample time on the companion computer's clock ([ROS2 Bridge](ros2-bridge.md#topics-services-and-parameters)); an offset between the two computers makes TF and messages look stale or in the future, causing RViz2 to drop them. Keep both within a few milliseconds of the same NTP server.

A Raspberry Pi 5 without a backup RTC battery boots from its last saved time until NTP corrects it, and local routers often serve the wrong time.

### Checking and choosing a server

Check local sync status on each machine:

```bash
timedatectl
```

Verify that a candidate NTP server is reachable and accurate using [`tools/setup/ntp_offset.py`](../../tools/setup/ntp_offset.py) (standard-library Python 3.10+, shipped in both the repository and every Host Tools Bundle):

```bash
tools/setup/ntp_offset.py pool.ntp.org
```

Pick a server that answers with a small offset on a synchronized host (for example `0.pool.ntp.org` or a national time service).

### Configuring `systemd-timesyncd`

On Ubuntu, configure `systemd-timesyncd` via a drop-in file (an empty `NTP=` clears any router-supplied server), then enable and restart the service on each machine:

```bash
sudo mkdir -p /etc/systemd/timesyncd.conf.d && printf "[Time]\nNTP=\nNTP=0.pool.ntp.org\nFallbackNTP=1.pool.ntp.org 2.pool.ntp.org\n" | sudo tee /etc/systemd/timesyncd.conf.d/50-ntp.conf && sudo timedatectl set-ntp true && sudo systemctl restart systemd-timesyncd
```

On a companion running `chrony` instead, configure `/etc/chrony/chrony.conf` and check `chronyc tracking`.

### Comparing the two clocks

Measure both hosts against the same NTP server (streaming `ntp_offset.py` over stdin avoids needing a local copy on the companion):

```bash
tools/setup/ntp_offset.py pool.ntp.org
ssh user@companion python3 - pool.ntp.org < tools/setup/ntp_offset.py
```

The difference between the two offsets is the clock skew between the machines (accurate to roughly half the network round trip).

## ROS2

The ROS2 Bridge connects the Link to ROS2 Jazzy on the companion computer and is built from the repository with `colcon` (not shipped in the Host Tools Bundle). See [ROS2 Bridge](ros2-bridge.md) for building, `vehkernel-bridge.service`, and topics/services. `tools/flash/deploy.py` automatically pauses and restarts `vehkernel-bridge.service` around flashing; for manual `link_monitor.py` sessions on the same serial port, stop the service first (`systemctl --user stop vehkernel-bridge.service`).
