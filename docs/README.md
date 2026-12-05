# Documentation

| Section | Contents |
|---|---|
| [`getting-started/`](getting-started/) | First-time onboarding checklists, environment setup and board examples |
| [`operations/`](operations/) | Task-first operator runbooks, calibration, tuning and troubleshooting |
| [`reference/`](reference/) | System architecture, codegen, estimation, navigation and controller design |
| [`dev/`](dev/) | Firmware build presets, SITL simulation and L0–L5 testing workflows |
| [`reports/`](reports/) | Hardware tuning case studies and controller A/B/C benchmarks |
| [`boards/`](boards/) | One page per supported board: connectors, ports and wiring |
| [`adr/`](adr/README.md) | Architecture decision records: why the firmware is built the way it is |
| [`specs/`](specs/README.md) | Milestone specs: what each milestone set out to build |
| [`agents/`](agents/) | Workflow rules for the issue tracker, triage labels and handoff between sessions, written for AI coding agents and followed by human contributors too |
| [`../GLOSSARY.md`](../GLOSSARY.md) | The project vocabulary; docs, code and issues use its terms |

## Guides

### Getting Started

| Guide | Contents |
|---|---|
| [Environment setup](getting-started/setup.md) | Role-based host, companion and desktop setup (`vk_setup.py`), `vk` wrapper, udev rules, `vehkernel-bridge.service` |
| [First deployment](getting-started/first-deployment.md) | End-to-end walkthrough from a fresh C50C V1.1 and companion computer to ROS2 and a first bench drive |
| [Board examples](getting-started/examples.md) | Building, flashing, SITL and lessons for the board examples |

### Operations

| Guide | Contents |
|---|---|
| [Flashing](operations/flashing.md) | SWD, the serial flasher, remote `deploy.py`, rebooting into the bootloader |
| [Companion computer](operations/companion-computer.md) | Host tools bundle, unpacking, parameters, flashing, clock synchronization |
| [Companion networking](operations/companion-networking.md) | Wi-Fi power save, sysctl UDP buffers, CycloneDDS unicast XML, `vk_net.py`, Foxglove vs RViz2 |
| [ROS2 Bridge](operations/ros2-bridge.md) | Installing ROS2 Jazzy, building and running the Bridge, topics, services, parameters, frames |
| [Vehicle calibration](operations/calibration.md) | Guided L0–L3 calibration (`vk_calibrate`), dependency locking, Floor/Bench motor ID, `mag_cal.py` and `accel_check.py` |
| [Sensor verification](operations/sensor-verification.md) | Live calibration preview (`vk_verify --web`/`--cli`), six-stage extrinsic/odometry verification SOP, pass thresholds |
| [Autonomous navigation](operations/navigation.md) | Operator launch runbook for `slam_toolbox`, `rtabmap`, AMCL, SITL, RC takeover, and controller selection |
| [MCU inner-loop tuning](operations/mcu-inner-loop-tuning.md) | FOPDT plant identification, safe `/bridge` PI/feedforward tuning, and verification checks |
| [Driving the wheels](operations/driving.md) | Safety conditions, arming, motor bring-up, driving, odometry, remote control |
| [Link monitor](operations/link-monitor.md) | Live view, checks, attitude, parameters, recording a log |
| [Local display](operations/local-display.md) | Status bar, pages, user key, local menu, display protection |
| [Logging](operations/logging.md) | ULog recording, profiles, dropouts, opening logs, replay |
| [Troubleshooting](operations/troubleshooting.md) | Symptom-indexed quick reference across container builds, serial ports, flashing, ROS2 discovery, estimation and arming |

### Reference

| Guide | Contents |
|---|---|
| [Architecture](reference/architecture.md) | Software layers, bus backbone, work queues, control chain, Links and safety boundaries |
| [Configuration and codegen](reference/configuration-and-codegen.md) | Kconfig layers, board definitions, topic schemas, parameter definitions and code generators |
| [Estimation](reference/estimation.md) | Attitude estimators, heading fusion, magnetic declination, board orientation check |
| [Navigation architecture](reference/navigation-architecture.md) | Vehicle profile TOML schema, sensor classes, `rtabmap` 3-DoF pipeline, costmaps, `MOT_OUT_MAX` |
| [LQR path controller](reference/lqr-controller.md) | Control formulation, parameter reference, tuning workflow |

### Development

| Guide | Contents |
|---|---|
| [Building](dev/building.md) | Devcontainer, host tools, presets, Kconfig |
| [SITL](dev/sitl.md) | Options, report, motion profiles, transports |
| [Testing](dev/testing.md) | Test layers (L0–L5), `ctest`, estimator replay, fuzzing, CI jobs, bring-up image, hardware checks |

### Reports

| Report | Contents |
|---|---|
| [C50C inner-loop Stage-A](reports/c50c-inner-loop-stage-a.md) | C50C V1.1 root-cause latency investigation and Stage-A inner-loop tuning results |
| [Controller benchmark](reports/controller-benchmark.md) | LQR field-tuning progression (v0–v5), A/B/C hardware benchmark (`rpp` vs `mppi` vs `lqr`), and optimization roadmap |

### Hardware / Boards & Design Reference

| Document | Contents |
|---|---|
| [C50C V1.1](boards/c50c-v1_1.md) | C50C V1.1 connectors, ports and wiring ([ADR-0024](adr/0024-c50c-v1_1-board.md)) |
| [Architecture Decision Records](adr/README.md) | Every architectural decision and why it was made |
| [Milestone specs](specs/README.md) | What each milestone set out to build and its hardware verification |
| [Glossary](../GLOSSARY.md) | The project vocabulary; docs, code and issues use its terms |

## Agent documentation

Maintainer and AI coding agent workflow documents live under [`agents/`](agents/):

| Document | Contents |
|---|---|
| [Issue tracker](agents/issue-tracker.md) | Managing GitHub issues, sub-issues and specs with `gh` |
| [Triage labels](agents/triage-labels.md) | Five-role issue triage vocabulary |
| [Domain docs](agents/domain.md) | Maintaining `GLOSSARY.md` and `docs/adr/` |
| [Handoff](agents/handoff.md) | Starting a session, finishing a ticket and ending a session |
| [Delegation](agents/delegation.md) | Splitting implementation work through agy or a Claude Code session |
| [Delegating to agy](agents/delegating-to-agy.md) | Sandboxing the Antigravity CLI for ticket work: install, login, running, checking the sandbox |

## Repository layout

| Directory | Contents |
|---|---|
| `app/` | Entry points: firmware image and SITL executable |
| `boards/` | Board definitions and board defconfigs |
| `bootloader/` | The Vehkernel bootloader |
| `bridge/` | ROS2 packages for the companion computer (ADR-0027, ADR-0029, ADR-0030): `vehkernel_msgs`, `vehkernel_bridge`, `vehkernel_lqr_controller`, `vehkernel_nav_behaviors`, `vehkernel_bringup`, and `vehkernel_calibrate` |
| `cmake/` | Toolchain, Kconfig integration, generator invocation and the layering rules |
| `core/` | Bus, work queues, parameter runtime and the types shared by modules and Links |
| `docs/` | This documentation |
| `drivers/` | Driver layer: device drivers |
| `examples/` | Board examples, one component at a time |
| `external/` | External code, pinned as git submodules |
| `hal/` | Interface layer: HAL interfaces |
| `lib/` | Estimation math components |
| `modules/` | Module layer: one directory per module |
| `platform/` | Platform layer: one directory per platform, SITL among them |
| `schema/` | Topic schemas, enums whose values cross the wire, and log profiles |
| `sim/` | SITL's simulated devices and the ground vehicle they move |
| `soc/` | One directory per SoC, grouped by vendor and family |
| `test/` | Tests, by layer ([Testing](dev/testing.md)) |
| `tools/` | Host tools, one directory per purpose (`agy/`, `bootloader/`, `bringup/`, `bundle/`, `examples/`, `firmware/`, `flash/`, `generators/`, `kconfig/`, `link/`, `log/`, `nav/`, `setup/`, `socdb/`) |
| `tools/setup/` | Role-based setup CLI (`vk_setup.py`), worktree-safe `vk` wrapper, `ntp_offset.py`, udev rules, and user `systemd` templates ([ADR-0028](adr/0028-host-environment-setup.md)) |
| `.devcontainer/` | The pinned development image used locally and by CI |
| `.github/` | CI workflow, issue forms and the pull request template |

Parameter definitions (`params.toml`) live in the directory of their module or driver, so they move or disappear together with their module (ADR-0012). Log profiles span several modules' topics and live beside the schema, in `schema/log_profiles.toml` (ADR-0019).
