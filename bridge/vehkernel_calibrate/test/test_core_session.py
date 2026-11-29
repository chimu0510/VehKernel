# SPDX-License-Identifier: GPL-3.0-or-later
"""Seam A pure-Python tests for CalibrationSession event/action contract."""

from __future__ import annotations

import json
from collections.abc import Mapping
from typing import Any

from vehkernel_calibrate.core.dag import CalibrationDag, StepState
from vehkernel_calibrate.core.session import (
    NOOP_TEST_STEP_ID,
    CalibrationSession,
    CancelStep,
    CommitResult,
    ConfirmPrompt,
    Error,
    PreviewResult,
    ProgressUpdate,
    PromptUser,
    StartStep,
    StepContext,
    StepStateChanged,
)


class FakeTransport:
    def __init__(self, params: dict[str, int | float] | None = None, flash_ok: bool = True):
        self.params: dict[str, int | float] = params or {
            "SENS_BOARD_ROT": 0,
            "CAL_GYR_XOFF": 0.0,
            "CAL_GYR_YOFF": 0.0,
            "CAL_GYR_ZOFF": 0.0,
            "CAL_GYR_FP": 0,
        }
        self.writes: list[tuple[str, int | float]] = []
        self.flash_ok = flash_ok
        self.flash_waits = 0

    def list_params(self) -> dict[str, int | float]:
        return dict(self.params)

    def get_param(self, name: str) -> int | float:
        return self.params[name]

    def set_param(self, name: str, value: int | float) -> None:
        self.writes.append((name, value))
        self.params[name] = value

    def wait_flash_saved(self, timeout_s: float = 5.0) -> bool:
        self.flash_waits += 1
        return self.flash_ok


class DummyGyroRunner:
    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list:
        ctx.proposed_params = {"CAL_GYR_XOFF": 0.01, "CAL_GYR_YOFF": -0.02, "CAL_GYR_ZOFF": 0.005}
        ctx.ready_to_commit = True
        return [
            ProgressUpdate(step_id=ctx.step_id, progress=1.0, message="Collected"),
            PreviewResult(step_id=ctx.step_id, proposed_params=dict(ctx.proposed_params), summary="Gyro preview"),
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list:
        return []


def test_events_are_json_serializable() -> None:
    events = [
        StepStateChanged("gyro_bias", "READY", "VALID", ()),
        PromptUser("noop_test", "p1", "Confirm?"),
        ProgressUpdate("gyro_bias", 0.5, "Halfway"),
        PreviewResult("gyro_bias", {"CAL_GYR_XOFF": 0.01}, "Ready"),
        Error("motor_id", "step_locked", "Locked"),
    ]
    for ev in events:
        parsed = json.loads(ev.to_json())
        assert parsed["event_type"] == type(ev).__name__


def test_locked_step_rejected() -> None:
    transport = FakeTransport()
    session = CalibrationSession(transport, dag=CalibrationDag())
    events = session.dispatch(StartStep("motor_id"))
    assert len(events) == 1
    assert isinstance(events[0], Error)
    assert events[0].code == "step_locked"
    assert "board_alignment" in events[0].message
    assert transport.writes == []


def test_noop_test_full_lifecycle() -> None:
    transport = FakeTransport()
    session = CalibrationSession(transport)
    e1 = session.dispatch(StartStep(NOOP_TEST_STEP_ID))
    assert isinstance(e1[0], PromptUser)

    e2 = session.dispatch(ConfirmPrompt(NOOP_TEST_STEP_ID, e1[0].prompt_id, "ok"))
    assert any(isinstance(e, PreviewResult) for e in e2)
    assert transport.writes == []

    e3 = session.dispatch(CommitResult(NOOP_TEST_STEP_ID))
    assert transport.flash_waits == 1
    assert isinstance(e3[0], StepStateChanged)
    assert e3[0].new_state == StepState.VALID.value
    assert transport.writes == []


def test_no_writes_before_commit_and_abort_leaves_mcu_untouched() -> None:
    transport = FakeTransport()
    session = CalibrationSession(transport)
    session.sync()
    session.register_runner("gyro_bias", DummyGyroRunner())

    events = session.dispatch(StartStep("gyro_bias"))
    assert any(isinstance(e, PreviewResult) for e in events)
    assert transport.writes == []

    cancel_events = session.dispatch(CancelStep("gyro_bias"))
    assert isinstance(cancel_events[0], StepStateChanged)
    assert transport.writes == []
    assert transport.params["CAL_GYR_XOFF"] == 0.0
    assert transport.params["CAL_GYR_FP"] == 0


def test_commit_requires_flash_saved() -> None:
    transport = FakeTransport(flash_ok=False)
    session = CalibrationSession(transport)
    session.sync()
    session.register_runner("gyro_bias", DummyGyroRunner())

    session.dispatch(StartStep("gyro_bias"))
    commit_events = session.dispatch(CommitResult("gyro_bias"))
    assert isinstance(commit_events[0], Error)
    assert commit_events[0].code == "flash_save_timeout"
    assert session.dag.state("gyro_bias") == StepState.READY


def test_register_default_routines_covers_all_l1_to_l3_steps() -> None:
    from vehkernel_calibrate.routines import register_default_routines

    class _SubTransport(FakeTransport):
        def subscribe_telemetry(self, topic: str, callback: object) -> None:
            pass

    session = CalibrationSession(_SubTransport())
    register_default_routines(session)
    expected = {
        "gyro_bias",
        "accel_6face",
        "mag_3d",
        "radio_rc",
        "board_alignment",
        "motor_id",
        "rgbd_tilt_height",
        "lidar_orientation",
        "rgbd_yaw",
    }
    assert expected.issubset(session._runners.keys())


def test_runner_error_clears_active_step_so_retry_succeeds() -> None:
    class _FailingThenPassingRunner:
        def __init__(self) -> None:
            self.calls = 0
            self.cancelled = False

        def on_start(self, ctx: StepContext, options: dict[str, object]) -> list[object]:
            ctx.pending_prompt_id = "go"
            return [PromptUser(step_id=ctx.step_id, prompt_id="go", message="Go")]

        def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[object]:
            self.calls += 1
            if self.calls == 1:
                return [Error(step_id=ctx.step_id, code="insufficient_data", message="Need more data")]
            ctx.proposed_params = {"CAL_GYR_XOFF": 0.01}
            ctx.ready_to_commit = True
            return [PreviewResult(step_id=ctx.step_id, proposed_params=dict(ctx.proposed_params), summary="ok")]

        def on_cancel(self) -> None:
            self.cancelled = True

        def live_status(self, _ctx: StepContext) -> str:
            return "live-ok"

    transport = FakeTransport()
    session = CalibrationSession(transport)
    session.sync()
    runner = _FailingThenPassingRunner()
    session.register_runner("gyro_bias", runner)

    session.dispatch(StartStep("gyro_bias"))
    assert session.live_status() == "live-ok"
    err_events = session.dispatch(ConfirmPrompt("gyro_bias", "go", "ok"))
    assert isinstance(err_events[0], Error)
    assert session.active_step is None
    assert runner.cancelled is True

    # Retrying the same step must succeed instead of failing with step_in_progress.
    retry_start = session.dispatch(StartStep("gyro_bias"))
    assert isinstance(retry_start[0], PromptUser)
    retry_ok = session.dispatch(ConfirmPrompt("gyro_bias", "go", "ok"))
    assert isinstance(retry_ok[0], PreviewResult)
