# SPDX-License-Identifier: GPL-3.0-or-later
"""Dependency-locked calibration DAG (ADR-0030, spec 0019).

Pure Python, standard library only.
"""

from __future__ import annotations

import enum
from collections.abc import Mapping
from dataclasses import dataclass

from .fingerprint import FINGERPRINT_STEPS, compute_step_fingerprint


class StepState(str, enum.Enum):
    """Five-state calibration step lifecycle (ADR-0030)."""

    UNSET = "UNSET"
    LOCKED = "LOCKED"
    READY = "READY"
    STALE = "STALE"
    VALID = "VALID"


class StepLockedError(RuntimeError):
    """Raised when attempting to start a LOCKED calibration step."""

    def __init__(self, step_id: str, missing_upstreams: list[str]):
        self.step_id = step_id
        self.missing_upstreams = list(missing_upstreams)
        missing_str = ", ".join(self.missing_upstreams)
        super().__init__(f"Step '{step_id}' is LOCKED; missing required upstream step(s): {missing_str}")


@dataclass(frozen=True)
class StepSpec:
    """Static definition of one calibration step in the DAG."""

    id: str
    level: int
    description: str
    requires: tuple[str, ...] = ()
    recommends: tuple[str, ...] = ()
    params: tuple[str, ...] = ()
    fingerprint_param: str | None = None


# Canonical Spec 0019 / ADR-0030 calibration step graph in topological order.
STEP_SPECS: tuple[StepSpec, ...] = (
    StepSpec(
        id="board_orientation",
        level=0,
        description="Board whole-rotation mounting (SENS_BOARD_ROT)",
        params=("SENS_BOARD_ROT",),
    ),
    StepSpec(
        id="frame_geometry",
        level=0,
        description="Vehicle frame type and wheel geometry (FRAME_TYPE, WHL_RADIUS, WHL_TRACK)",
        params=("FRAME_TYPE", "WHL_RADIUS", "WHL_TRACK"),
    ),
    StepSpec(
        id="gyro_bias",
        level=1,
        description="Stationary gyroscope bias calibration",
        requires=("board_orientation",),
        params=("CAL_GYR_XOFF", "CAL_GYR_YOFF", "CAL_GYR_ZOFF"),
        fingerprint_param="CAL_GYR_FP",
    ),
    StepSpec(
        id="accel_6face",
        level=1,
        description="Six-face (or conditioned reduced-pose) accelerometer offset and scale",
        requires=("board_orientation",),
        params=(
            "CAL_ACC_XOFF",
            "CAL_ACC_YOFF",
            "CAL_ACC_ZOFF",
            "CAL_ACC_XSCALE",
            "CAL_ACC_YSCALE",
            "CAL_ACC_ZSCALE",
        ),
        fingerprint_param="CAL_ACC_FP",
    ),
    StepSpec(
        id="mag_3d",
        level=1,
        description="3D magnetometer hard/soft-iron ellipsoid calibration",
        requires=("board_orientation",),
        params=(
            "CAL_MAG_XOFF",
            "CAL_MAG_YOFF",
            "CAL_MAG_ZOFF",
            "CAL_MAG_XSCALE",
            "CAL_MAG_YSCALE",
            "CAL_MAG_ZSCALE",
        ),
        fingerprint_param="CAL_MAG_FP",
    ),
    StepSpec(
        id="radio_rc",
        level=1,
        description="Remote-control stick bounds, centres, and axis mapping",
        requires=(),
        params=(
            "RC1_MIN",
            "RC1_TRIM",
            "RC1_MAX",
            "RC1_REV",
            "RC2_MIN",
            "RC2_TRIM",
            "RC2_MAX",
            "RC2_REV",
            "RC3_MIN",
            "RC3_TRIM",
            "RC3_MAX",
            "RC3_REV",
            "RC4_MIN",
            "RC4_TRIM",
            "RC4_MAX",
            "RC4_REV",
            "RC_MAP_VX",
            "RC_MAP_YAW",
        ),
        fingerprint_param="CAL_RC_FP",
    ),
    StepSpec(
        id="board_alignment",
        level=2,
        description="Fine board-to-body trim alignment (SENS_TRIM_ROLL/PITCH/YAW)",
        requires=("accel_6face",),
        params=("SENS_TRIM_ROLL", "SENS_TRIM_PITCH", "SENS_TRIM_YAW"),
        fingerprint_param="CAL_TRIM_FP",
    ),
    StepSpec(
        id="motor_id",
        level=2,
        description="Motor side, polarity, and encoder polarity identification",
        requires=("board_orientation", "frame_geometry", "gyro_bias", "accel_6face", "board_alignment"),
        recommends=("mag_3d",),
        params=(
            "WHL_LEFT_OUT",
            "WHL_RIGHT_OUT",
            "WHL_REAR_L_OUT",
            "WHL_REAR_R_OUT",
            "MOT1_REV",
            "MOT2_REV",
            "MOT3_REV",
            "MOT4_REV",
            "MOT1_ENC_REV",
            "MOT2_ENC_REV",
            "MOT3_ENC_REV",
            "MOT4_ENC_REV",
            "MOT1_ENC_CH",
            "MOT2_ENC_CH",
            "MOT3_ENC_CH",
            "MOT4_ENC_CH",
        ),
        fingerprint_param="CAL_MOT_FP",
    ),
    StepSpec(
        id="rgbd_tilt_height",
        level=3,
        description="RGB-D camera roll, pitch, and height from floor plane",
        requires=("board_alignment",),
    ),
    StepSpec(
        id="lidar_orientation",
        level=3,
        description="LiDAR inverted-mount check and yaw alignment from motion",
        requires=("gyro_bias", "motor_id"),
    ),
    StepSpec(
        id="rgbd_yaw",
        level=3,
        description="RGB-D camera yaw alignment against LiDAR",
        requires=("rgbd_tilt_height", "lidar_orientation"),
    ),
)


class CalibrationDag:
    """Tracks step states, enforces hard locks, and cascades STALE invalidation."""

    def __init__(self, specs: tuple[StepSpec, ...] = STEP_SPECS):
        self._specs: dict[str, StepSpec] = {s.id: s for s in specs}
        self._order: tuple[str, ...] = tuple(s.id for s in specs)
        self._dependents: dict[str, list[str]] = {s.id: [] for s in specs}
        for s in specs:
            for req in s.requires:
                if req not in self._specs:
                    raise ValueError(f"Step '{s.id}' requires unknown step '{req}'")
                self._dependents[req].append(s.id)

        self._states: dict[str, StepState] = {}
        self._fingerprints: dict[str, int] = {}
        for s in specs:
            self._states[s.id] = StepState.READY if not s.requires else StepState.LOCKED

    @property
    def step_ids(self) -> tuple[str, ...]:
        return self._order

    def spec(self, step_id: str) -> StepSpec:
        return self._specs[step_id]

    def state(self, step_id: str) -> StepState:
        return self._states[step_id]

    def states(self) -> dict[str, StepState]:
        return dict(self._states)

    def fingerprint(self, step_id: str) -> int | None:
        return self._fingerprints.get(step_id)

    def missing_upstreams(self, step_id: str) -> list[str]:
        """Returns required upstream step IDs that are not currently VALID."""
        spec = self._specs[step_id]
        return [req for req in spec.requires if self._states[req] != StepState.VALID]

    def check_can_start(self, step_id: str) -> None:
        """Enforces hard lock on LOCKED steps or steps with non-VALID upstreams."""
        if step_id not in self._specs:
            raise KeyError(f"Unknown calibration step: {step_id}")
        missing = self.missing_upstreams(step_id)
        if self._states[step_id] == StepState.LOCKED or missing:
            raise StepLockedError(step_id, missing)

    def transitive_dependents(self, step_id: str) -> list[str]:
        """Returns all downstream steps in topological order."""
        visited: set[str] = set()
        queue = list(self._dependents[step_id])
        while queue:
            dep = queue.pop(0)
            if dep not in visited:
                visited.add(dep)
                queue.extend(self._dependents[dep])
        return [sid for sid in self._order if sid in visited]

    def _refresh_locks(self) -> None:
        """Updates LOCKED <-> READY transitions for uncalibrated steps."""
        for sid in self._order:
            st = self._states[sid]
            if st in (StepState.VALID, StepState.STALE):
                continue
            missing = self.missing_upstreams(sid)
            self._states[sid] = StepState.LOCKED if missing else StepState.READY

    def mark_unset(self, step_id: str) -> None:
        """Marks a step UNSET (resolves to READY or LOCKED) and invalidates dependents."""
        self._fingerprints.pop(step_id, None)
        self._states[step_id] = StepState.UNSET
        self._cascade_stale(step_id)
        self._refresh_locks()

    def mark_valid(self, step_id: str, fingerprint: int | None = None) -> list[str]:
        """Marks a step VALID; cascades STALE to dependents if fingerprint changed.

        Returns the list of downstream step IDs marked STALE.
        """
        prev_fp = self._fingerprints.get(step_id)
        prev_state = self._states[step_id]
        self._states[step_id] = StepState.VALID
        if fingerprint is not None:
            self._fingerprints[step_id] = fingerprint

        fp_changed = (
            prev_fp is not None and fingerprint is not None and prev_fp != fingerprint
        )
        was_invalidated = prev_state == StepState.STALE
        staled: list[str] = []
        if fp_changed or was_invalidated:
            staled = self._cascade_stale(step_id)
        self._refresh_locks()
        return staled

    def invalidate_step(self, step_id: str) -> list[str]:
        """Marks a VALID step STALE and cascades STALE to all VALID dependents."""
        staled: list[str] = []
        if self._states[step_id] == StepState.VALID:
            self._states[step_id] = StepState.STALE
            staled.append(step_id)
        staled.extend(self._cascade_stale(step_id))
        self._refresh_locks()
        return staled

    def _cascade_stale(self, step_id: str) -> list[str]:
        staled: list[str] = []
        for dep in self.transitive_dependents(step_id):
            if self._states[dep] == StepState.VALID:
                self._states[dep] = StepState.STALE
                staled.append(dep)
        return staled

    def sync_from_mcu_params(self, params: Mapping[str, int | float]) -> None:
        """Evaluates every step's state from MCU parameters and stored fingerprints."""
        computed_fps: dict[str, int] = {}

        for sid in self._order:
            spec = self._specs[sid]
            if spec.level == 0:
                has_all = all(p in params for p in spec.params)
                self._states[sid] = StepState.VALID if has_all else StepState.READY
                continue

            if spec.fingerprint_param is None:
                # L3 companion-side steps: default to READY/LOCKED unless already VALID/STALE
                if self._states[sid] not in (StepState.VALID, StepState.STALE):
                    self._states[sid] = StepState.LOCKED if self.missing_upstreams(sid) else StepState.READY
                elif self.missing_upstreams(sid):
                    self._states[sid] = StepState.STALE
                continue

            fp_param = spec.fingerprint_param
            stored_fp = int(params.get(fp_param, 0))
            int_names, float_names, upstream_names = FINGERPRINT_STEPS[fp_param]
            have_inputs = all(name in params for name in (*int_names, *float_names))
            have_upstreams = all(
                name in computed_fps or name in params for name in upstream_names
            )

            if have_inputs and have_upstreams:
                upstream_vals = [
                    computed_fps[name] if name in computed_fps else int(params[name])
                    for name in upstream_names
                ]
                expected_fp = compute_step_fingerprint(fp_param, params, upstream_fps=upstream_vals)
                computed_fps[fp_param] = expected_fp
            else:
                expected_fp = None

            if stored_fp == 0:
                self._fingerprints.pop(sid, None)
                self._states[sid] = StepState.LOCKED if self.missing_upstreams(sid) else StepState.READY
            else:
                self._fingerprints[sid] = stored_fp
                if expected_fp is not None and stored_fp == expected_fp and not self.missing_upstreams(sid):
                    self._states[sid] = StepState.VALID
                else:
                    self._states[sid] = StepState.STALE
