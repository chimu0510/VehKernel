# SPDX-License-Identifier: GPL-3.0-or-later
# Bounded open-loop direct-actuator pulse setpoint (ADR-0005, ADR-0013,
# ADR-0030): drives one output open-loop for a bounded duration, bypassing the
# wheel speed loop and the vehicle model. Inbound only: it arrives over a Link,
# stamped with the time it arrived and tagged with the Link as its source; its
# consumers drop it unless in TEST mode from the source in control while armed
# and emergency stop released.
uint64 timestamp
uint8 source                            # who sent it: a Link instance
uint8 output_index                      # 1..4 (1-based output number)
float32 duty                            # -1 to 1, clamped by firmware to min(MOT_OUT_MAX, 0.25)
uint16 duration_ms                      # clamped by firmware to [50, 600] ms
uint16 sequence                         # monotonic per-sender; duplicates are ignored
