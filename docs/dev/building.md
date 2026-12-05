# Building

## Development environment

Vehkernel builds in a container. Every tool that affects build output—from the Arm toolchain, CMake, and Ninja to `kconfiglib`, `clang-tidy`, and Python tools—is pinned in the image built by [`.devcontainer/Dockerfile`](../../.devcontainer/Dockerfile) ([ADR-0016](../adr/0016-dependency-policy.md)). CI publishes pre-built `linux/amd64` and `linux/arm64` images to `ghcr.io/chimu0510/vehkernel-dev:latest` and runs in the same image. **Run `cmake` and `ctest` inside the container, not on the host.**

Third-party C code (FreeRTOS, CMSIS, ST LL, TinyUSB) is pinned as git submodules under `external/`. Clone with `--recurse-submodules`, or run `git submodule update --init --recursive` in an existing clone.

There are two ways into the container:

- **VS Code Dev Containers:** Open the repository and select **Reopen in Container**. [`.devcontainer/devcontainer.json`](../../.devcontainer/devcontainer.json) pulls `ghcr.io/chimu0510/vehkernel-dev:latest`, and its integrated terminal runs inside the container.
- **Docker on the command line (`vk`):** Provision the `dev` role with [`tools/setup/vk_setup.py`](../../tools/setup/vk_setup.py) (`--role dev`), which installs Docker, pulls the image (or builds locally with `--build-local`), and installs [`tools/setup/vk`](../../tools/setup/vk) to `~/.local/bin/vk` ([Environment setup](../getting-started/setup.md)).

Run container commands through `vk` (omit `vk` inside VS Code Dev Containers):

```bash
vk cmake --preset test
vk cmake --build --preset test
vk ctest --preset test
```

Chain multiple commands with `vk bash -c "cmake --preset sitl && cmake --build --preset sitl"`.

Pull a newer image (`docker pull ghcr.io/chimu0510/vehkernel-dev:latest`) or rebuild locally (`tools/setup/vk_setup.py --role dev --build-local`) whenever `.devcontainer/Dockerfile`, `pyproject.toml`, `uv.lock`, or `.python-version` changes. A build directory configured on the host or at a different mount path fails to reconfigure; delete it (for example `rm -rf build/sitl`) and reconfigure inside the container.

### Container or host

| In the container | On the host |
|---|---|
| `cmake`, `ctest`, and every preset's build | Link monitor on a serial port (`--serial /dev/ttyACM0`), including log recording |
| SITL, unit tests, and estimator replay (`tools/log/`) | Flashing: `tools/flash/flash_serial.py`, `tools/flash/deploy.py`, `stm32flash`, `uploader.py`, OpenOCD |
| `clang-tidy`, code generators, and `reuse lint` | `tools/bringup/run_bringup.py` (flashes over SWD) |

Host flashing and serial tools require `python3-serial`, `stm32flash`, `openocd`, `dialout`/`plugdev` group membership, udev rules, and `ModemManager`/`brltty` mitigation. Provision and verify them with `tools/setup/vk_setup.py --role flash` ([Environment setup](../getting-started/setup.md#udev-rules-99-vehkernelrules)).

## Presets

[`CMakePresets.json`](../../CMakePresets.json) defines one preset per build target:

| Preset | Output |
|---|---|
| `c50c-v1_1` | C50C V1.1 firmware and bootloader. In `app/`: `vehkernel.elf`, `vehkernel.hex`, `vehkernel.bin` (S4+), `vehkernel.apj` (ADR-0023), and `vehkernel_with_bl.hex` (bootloader + firmware). In `bootloader/`: `vehkernel-bootloader.elf` and `.bin` (S0). Also packages the Host Tools Bundle tarball (`vehkernel-c50c-v1_1-<commit>.tar.gz`) |
| `c50c-v1_1-bringup` | C50C V1.1 L4 bring-up test image ([Testing](testing.md#bring-up-image)) |
| `c50c-v1_1-examples` | C50C V1.1 board examples under `app/examples/` ([Examples](../getting-started/examples.md)) |
| `sitl` | SITL executable for the development host ([SITL](sitl.md)) |
| `sitl-examples` | SITL-compatible board examples under `app/examples/` ([Examples](../getting-started/examples.md)) |
| `test` | Host unit and SITL tests run with `ctest --preset test` ([Testing](testing.md)), plus `vehkernel-replay` in `test/` ([Logging](../operations/logging.md#estimator-replay-and-comparison)) |
| `fuzz` | Link fuzz targets built with Clang-18, libFuzzer, and sanitizers, run with `ctest --preset fuzz` ([Testing](testing.md#fuzzing-the-link-decoders)) |

Configure and build a preset in the container:

```bash
vk cmake --preset c50c-v1_1
vk cmake --build --preset c50c-v1_1
```

Every firmware and bootloader build prints memory region usage; outgrowing a region fails the link (ADR-0017, ADR-0020). The bootloader budget is 16 KB (`BOOT` region) on the C50C. Two warnings from newlib's `nosys` stubs (`_getpid` and `_kill` not implemented) are expected.

The `sitl`, `sitl-examples`, `test`, and `fuzz` presets enable `VK_CLANG_TIDY=ON` and treat every warning as an error.

## Build configuration (Kconfig)

Kconfig decides what each build contains (ADR-0017). Layers are applied in order:
1. SoC defaults (`soc/<vendor>/<family>/<soc>/defconfig`, or `platform/sitl/defconfig` for SITL)
2. Board defaults (`boards/<board>/defconfig`)
3. Local debug overlay (`build/<preset>/debug.config`, never committed)
4. Any fragments listed in the `VK_DEBUG_OVERLAY` CMake cache variable (for example, `test/hardware/bringup.config` in `c50c-v1_1-bringup`)

Edit the local overlay by hand or interactively in the container; the next build reconfigures automatically:

```bash
vk cmake --build --preset c50c-v1_1 --target menuconfig
```
