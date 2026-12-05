# Flashing

Every board is flashed through its bootloader (ADR-0023). A board without an ArduPilot or PX4 bootloader of its own, such as the C50C, gets the Vehkernel bootloader once, through the STM32 system bootloader or a debug probe, and every later update goes through it with ArduPilot's `uploader.py`. The board's connectors and ports are on its board page, for example [C50C V1.1](../boards/c50c-v1_1.md).

## Prerequisites

All flashing tools (`flash_serial.py`, `deploy.py`, `stm32flash`, `uploader.py`, and `openocd`) run on the **host**, outside the development container, because they access USB devices or SSH directly ([Container or host](../dev/building.md#container-or-host)).

On Ubuntu 24.04 or Debian 12 / Raspberry Pi OS, install and verify the flashing prerequisites (`python3-serial`, `stm32flash`, `openocd`, `dialout`/`plugdev` groups, ST-Link and CH9102F udev rules from [`tools/setup/udev/99-vehkernel.rules`](../../tools/setup/udev/99-vehkernel.rules), and `ModemManager`/`brltty` mitigation; [Environment setup](../getting-started/setup.md)):

```bash
tools/setup/vk_setup.py --role flash
tools/setup/vk_setup.py --role flash --check
```

Log out and log back in if you were just added to `dialout` or `plugdev`.

## The Vehkernel bootloader

The Vehkernel bootloader sits in the `BOOT` region (`S0` on the C50C) and speaks the bootloader protocol of ArduPilot and PX4 at revision 5 on the ports the board definition lists: `SERIAL2` and `SERIAL1` on the C50C, both at `115200 8N1`, polled. After the first good command it answers on that port only.

At every start it reads RTC backup register 0, where the firmware leaves its request, and clears it:

- After `reboot --bootloader` (`RTC_BOOT_HOLD`) it stays until it is flashed or reset.
- After a plain `reboot` (`RTC_BOOT_FAST`) it starts the firmware at once.
- Otherwise it listens for 1 s (the boot window), then starts the firmware. Power-cycling the board while `uploader.py` waits is therefore always a way in.

It starts the firmware only when the app descriptor is present and its CRCs, size, and board ID match, and when its reset handler lies in the `FIRMWARE` region; otherwise it stays, so a cut-off update or an image for another board never runs. An update erases and writes the `FIRMWARE` region only (`S4` to `S7`), so stored parameters and the event log survive it.

CI runs the bootloader's SITL build on a pty against the pinned `uploader.py` (`test/sitl/check_bootloader.py`, the `sitl_bootloader` test): an image for the board flashes, verifies, and starts; an image for another board is refused before anything is erased; an upload cut off midway leaves an image that does not start until a new upload recovers it; and the boot requests and boot window behave as above.

## A new board: `new-board`

On a board with a download circuit, such as the C50C's one-key download port (`SERIAL2`), the adapter's RTS drives `BOOT0` and its DTR (with RTS) drives `NRST`, so the STM32 system bootloader is entered and left without touching the board; the board definition declares `download = "DTR_RTS"`. `tools/flash/flash_serial.py` runs `stm32flash` on the host with that sequence and reads the Flash layout from the build's board definition. It defaults to `build/c50c-v1_1` and `/dev/ttyACM0` unless given `--build` and `--port`, which go before the subcommand (for example `flash_serial.py --port /dev/ttyACM1 reset`).

A new board, or one still running vendor firmware, is flashed once with `new-board`. The command backs up the whole chip into `<board>_flash_<time>.bin` in the current directory or the file given with `--backup`, erases the chip, and writes `vehkernel_with_bl.hex` (the Vehkernel bootloader in `S0` and the firmware from `S4`). It takes about 2 minutes at 115200 baud. Nothing is erased if the backup fails or comes back short, and an existing backup file is never overwritten; `--no-backup` erases without one.

> [!WARNING]
> **Always pass `--backup` outside both the repository root and any unpacked bundle directory.** Saving a dump inside the repository root breaks `reuse_lint`, and saving inside an unpacked bundle directory risks losing the backup when `deploy.py` replaces that directory on the next deploy. Write local backups to `/tmp/`, `~/`, or git-ignored `vendor/`:

```bash
tools/flash/flash_serial.py new-board --backup ~/c50c_v1_1_flash.bin
```

`backup <file>` only reads the chip, and `reset` restarts the board through the download circuit. The system bootloader runs at 115200 baud unless given `--baud`. The same commands rescue a board whose bootloader is damaged.

## Updates: `update`

Every later update goes through the Vehkernel bootloader:

```bash
tools/flash/flash_serial.py update
```

1. It asks the firmware over its Link on the port to reboot into the bootloader, as `link_monitor.py --serial <port> reboot --bootloader` does (at 921600 baud unless given `--link-baud`). A firmware that refuses (because it is armed) stops the update there.
2. When no Link answers (for example because no firmware runs or a board example has no Link reboot handler), it restarts the board through the download circuit and polls for the bootloader. If nothing answers for 2 s, it prompts you to power-cycle the board.
3. The pinned `uploader.py` (`tools/bootloader/external/`) writes `vehkernel.apj`, verifies it, and starts the firmware. It runs through `tools/flash/run_uploader.py`, which releases DTR and RTS each time `uploader.py` opens the port so RTS does not hold `BOOT0` high after `reboot --bootloader`.
4. It reads the booted firmware's identity over the Link (`link_monitor.py firmware`, ADR-0023) and verifies its commit matches `git_identity` in the `.apj` (`--no-verify` skips this check).

The tool exits `1` on `stm32flash`/`uploader.py` failure, reboot refusal, board ID mismatch, timeout (3 minutes), or commit mismatch; and `2` when an image exceeds its region, a required build/tool is missing, or `--backup` already exists. `uploader.py` requires `pyserial` on the host ([Building](../dev/building.md)).

To flash a specific image instead of the build's default `vehkernel.apj`, such as a board example ([Examples](../getting-started/examples.md)), pass `--image` to `update`:

```bash
tools/flash/flash_serial.py --port /dev/ttyACM0 --build build/c50c-v1_1-examples update --image build/c50c-v1_1-examples/app/examples/example-01-led.apj
```

`update` also works on a port without a download circuit, such as the C50C's `SERIAL1`: over the Link, or by power-cycling the board while `update` waits. `uploader.py` may also be run directly:

```bash
tools/link/link_monitor.py --serial /dev/ttyACM0 reboot --bootloader
python3 tools/bootloader/external/uploader.py --port /dev/ttyACM0 --no-extf build/c50c-v1_1/app/vehkernel.apj
```

## Running from a bundle

On a companion computer, `tools/flash/flash_serial.py` runs directly from an unpacked Host Tools Bundle ([Companion computer](companion-computer.md)). When started from inside a bundle, `--build` defaults to the bundle directory itself:

```bash
tools/flash/flash_serial.py update
```

It reads `generated/board/board.json`, `app/vehkernel.apj`, and `generated/schema/python/` from the bundle, without requiring a build tree on the companion computer.

### From the development host in one command

When the board is wired to a companion computer reachable over SSH, `tools/flash/deploy.py` copies the build's bundle there, unpacks it, and runs `flash_serial.py` in one command from the development host (outside the container):

```bash
tools/flash/deploy.py user@companion
```

It deploys the `c50c-v1_1` archive (`--preset` picks another board, `--archive` picks a specific tarball) and warns if the build does not match the checkout's commit. Arguments after the host go to `flash_serial.py` (`update` by default):

```bash
tools/flash/deploy.py user@companion --port /dev/vehkernel-download update
tools/flash/deploy.py user@companion --port /dev/vehkernel-download new-board --backup ../c50c_v1_1_flash.bin
```

The bundle unpacks into `~/vehkernel/vehkernel-<preset>-<commit>/` (`--remote-dir` changes `vehkernel`), replacing any older copy of the same build (`rm -rf`). On remote `new-board`, always pass `--backup` outside the unpacked directory, such as `../c50c_v1_1_flash.bin` (writes to `~/vehkernel/c50c_v1_1_flash.bin`) or `/home/<user>/c50c_v1_1_flash.bin`. Never pass `~/...` (the local shell expands `~` to your development host's home directory, and `flash_serial.py` does not expand a quoted `~`). Put SSH options in `~/.ssh/config`; `--dry-run` previews commands without executing.

By default, `deploy.py` checks if the user `systemd` unit `vehkernel-bridge.service` is active on the companion computer ([Running the Bridge as a user service](ros2-bridge.md#running-the-bridge-as-a-user-service)), stops it before flashing, and restarts it afterwards—even if flashing fails—without `sudo`. Pass `--bridge-service <unit>` for another unit name, or `--no-bridge-service` to skip coordination. Stop any manual Bridge or `link_monitor.py` session holding the serial device first.

## Over SWD

Connect an ST-Link to the board's SWD header. OpenOCD runs on the host, outside the development container. Install `openocd` and the ST-Link udev rules via `tools/setup/vk_setup.py --role flash` so OpenOCD runs without `sudo`. A new board gets bootloader and firmware; later updates write firmware alone:

```bash
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "program build/c50c-v1_1/app/vehkernel_with_bl.hex verify reset exit"
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "program build/c50c-v1_1/app/vehkernel.elf verify reset exit"
```

Only the bootloader (`S0`) and firmware (`S4` onward) sectors are written; parameter and event log sectors in between are left untouched.

## Rebooting into the bootloader

The [Link monitor](link-monitor.md) restarts a disarmed board over any Link with `reboot`, or into the bootloader with `reboot --bootloader` (ADR-0023); both are refused while armed, and the board resets about 0.1 s after replying. In SITL a reboot exits with status `10`, or `11` for the bootloader (`sitl_reboot`).

```bash
tools/link/link_monitor.py --serial /dev/ttyACM0 reboot --bootloader
```
