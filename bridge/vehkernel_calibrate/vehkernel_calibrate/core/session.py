# SPDX-License-Identifier: GPL-3.0-or-later
"""UI-ready event/action CalibrationSession contract (ADR-0030, spec 0019).

Pure Python, standard library only (zero ROS2 imports).
"""

from __future__ import annotations

import json
from collections.abc import Callable, Mapping
from dataclasses import asdict, dataclass, field
from typing import Any, Protocol

from .dag import CalibrationDag, StepLockedError, StepState
from .fingerprint import compute_step_fingerprint


# --- Typed JSON-serializable Events ---


@dataclass(frozen=True)
class SessionEvent:
    """Base class for all JSON-serializable CalibrationSession events."""

    def to_dict(self) -> dict[str, Any]:
        payload = asdict(self)
        payload["event_type"] = type(self).__name__
        return payload

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), sort_keys=True)


@dataclass(frozen=True)
class StepStateChanged(SessionEvent):
    step_id: str
    old_state: str
    new_state: str
    missing_upstreams: tuple[str, ...] = ()


@dataclass(frozen=True)
class PromptUser(SessionEvent):
    step_id: str
    prompt_id: str
    message: str
    options: tuple[str, ...] = ("ok", "cancel")


@dataclass(frozen=True)
class ProgressUpdate(SessionEvent):
    step_id: str
    progress: float
    message: str = ""


@dataclass(frozen=True)
class PreviewResult(SessionEvent):
    step_id: str
    proposed_params: dict[str, int | float] = field(default_factory=dict)
    summary: str = ""


@dataclass(frozen=True)
class Error(SessionEvent):
    step_id: str | None
    code: str
    message: str


# --- Typed Actions ---


@dataclass(frozen=True)
class SessionAction:
    """Base class for UI actions dispatched to CalibrationSession."""

    step_id: str


@dataclass(frozen=True)
class StartStep(SessionAction):
    options: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class ConfirmPrompt(SessionAction):
    prompt_id: str
    response: str = "ok"


@dataclass(frozen=True)
class CancelStep(SessionAction):
    pass


@dataclass(frozen=True)
class CommitResult(SessionAction):
    pass


# --- Transport & Step Hook Protocols ---


class SessionTransport(Protocol):
    """Minimal transport interface required by CalibrationSession."""

    def list_params(self) -> dict[str, int | float]: ...

    def get_param(self, name: str) -> int | float: ...

    def set_param(self, name: str, value: int | float) -> None: ...

    def wait_flash_saved(self, timeout_s: float = 5.0) -> bool: ...


@dataclass
class StepContext:
    """State of an active, uncommitted calibration step."""

    step_id: str
    prior_state: StepState
    initial_params: dict[str, int | float]
    proposed_params: dict[str, int | float] = field(default_factory=dict)
    pending_prompt_id: str | None = None
    ready_to_commit: bool = False


class StepRunner(Protocol):
    """Pluggable step execution hook (runs without mutating MCU state)."""

    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list[SessionEvent]: ...

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[SessionEvent]: ...


class NoopTestRunner:
    """Built-in no-op/test step hook for verifying the full session lifecycle.

    Exercises PromptUser -> ConfirmPrompt -> ProgressUpdate -> PreviewResult ->
    CommitResult (including parameter_status.unsaved == 0 Flash check) without
    mutating any CAL_* calibration parameters.
    """

    def on_start(self, ctx: StepContext, options: Mapping[str, Any]) -> list[SessionEvent]:
        ctx.pending_prompt_id = "noop_confirm"
        return [
            PromptUser(
                step_id=ctx.step_id,
                prompt_id="noop_confirm",
                message="Ready to run no-op calibration check. Confirm to proceed.",
                options=("ok", "cancel"),
            )
        ]

    def on_prompt(self, ctx: StepContext, prompt_id: str, response: str) -> list[SessionEvent]:
        if response.lower() in ("cancel", "abort", "no"):
            ctx.pending_prompt_id = None
            return []
        ctx.pending_prompt_id = None
        ctx.proposed_params = {}
        ctx.ready_to_commit = True
        return [
            ProgressUpdate(step_id=ctx.step_id, progress=1.0, message="No-op check complete"),
            PreviewResult(
                step_id=ctx.step_id,
                proposed_params={},
                summary="No-op check passed; zero MCU calibration parameters modified.",
            ),
        ]


NOOP_TEST_STEP_ID = "noop_test"


class CalibrationSession:
    """Orchestrates guided calibration via typed events and actions.

    Enforces:
    - Hard locks on LOCKED steps (naming missing upstreams).
    - Zero MCU parameter writes before CommitResult.
    - Commit only reports done once Flash persistence completes (unsaved == 0).
    - Cancel/abort leaves MCU calibration state untouched.
    """

    def __init__(
        self,
        transport: SessionTransport,
        dag: CalibrationDag | None = None,
        flash_timeout_s: float = 5.0,
    ):
        self.transport = transport
        self.dag = dag if dag is not None else CalibrationDag()
        self.flash_timeout_s = flash_timeout_s
        self._listeners: list[Callable[[SessionEvent], None]] = []
        self._runners: dict[str, StepRunner] = {
            NOOP_TEST_STEP_ID: NoopTestRunner(),
        }
        self._active: StepContext | None = None

    def add_listener(self, listener: Callable[[SessionEvent], None]) -> None:
        self._listeners.append(listener)

    def register_runner(self, step_id: str, runner: StepRunner) -> None:
        self._runners[step_id] = runner

    @property
    def active_step(self) -> str | None:
        return self._active.step_id if self._active is not None else None

    def live_status(self) -> str | None:
        """Returns optional live progress text from the active runner while awaiting input."""
        if self._active is None:
            return None
        runner = self._runners.get(self._active.step_id)
        if runner is not None and hasattr(runner, "live_status"):
            return runner.live_status(self._active)
        return None

    def sync(self) -> list[SessionEvent]:
        """Reads MCU parameters and updates DAG states."""
        before = self.dag.states()
        params = self.transport.list_params()
        self.dag.sync_from_mcu_params(params)
        events: list[SessionEvent] = []
        for sid in self.dag.step_ids:
            old = before[sid]
            new = self.dag.state(sid)
            if old != new:
                events.append(
                    StepStateChanged(
                        step_id=sid,
                        old_state=old.value,
                        new_state=new.value,
                        missing_upstreams=tuple(self.dag.missing_upstreams(sid)),
                    )
                )
        self._emit_all(events)
        return events

    def dispatch(self, action: SessionAction) -> list[SessionEvent]:
        """Dispatches one UI action and returns emitted events."""
        if isinstance(action, StartStep):
            events = self._handle_start(action)
        elif isinstance(action, ConfirmPrompt):
            events = self._handle_prompt(action)
        elif isinstance(action, CancelStep):
            events = self._handle_cancel(action)
        elif isinstance(action, CommitResult):
            events = self._handle_commit(action)
        else:
            events = [Error(step_id=action.step_id, code="unknown_action", message=f"Unsupported action: {action}")]
        self._emit_all(events)
        return events

    def _emit_all(self, events: list[SessionEvent]) -> None:
        for ev in events:
            for listener in self._listeners:
                listener(ev)

    def _handle_start(self, action: StartStep) -> list[SessionEvent]:
        if self._active is not None:
            return [
                Error(
                    step_id=action.step_id,
                    code="step_in_progress",
                    message=f"Step '{self._active.step_id}' is already active",
                )
            ]

        if action.step_id != NOOP_TEST_STEP_ID:
            if action.step_id not in self.dag.step_ids:
                return [
                    Error(
                        step_id=action.step_id,
                        code="unknown_step",
                        message=f"Unknown calibration step '{action.step_id}'",
                    )
                ]
            try:
                self.dag.check_can_start(action.step_id)
            except StepLockedError as exc:
                return [
                    Error(
                        step_id=action.step_id,
                        code="step_locked",
                        message=str(exc),
                    )
                ]

        runner = self._runners.get(action.step_id)
        if runner is None:
            return [
                Error(
                    step_id=action.step_id,
                    code="unimplemented_step",
                    message=f"No runner registered for step '{action.step_id}'",
                )
            ]

        initial_params = self.transport.list_params()
        prior_state = (
            StepState.READY if action.step_id == NOOP_TEST_STEP_ID else self.dag.state(action.step_id)
        )
        ctx = StepContext(
            step_id=action.step_id,
            prior_state=prior_state,
            initial_params=initial_params,
        )
        self._active = ctx
        events = runner.on_start(ctx, action.options)
        if any(isinstance(e, Error) for e in events) and not ctx.ready_to_commit and ctx.pending_prompt_id is None:
            if hasattr(runner, "on_cancel"):
                runner.on_cancel()
            self._active = None
        return events

    def _handle_prompt(self, action: ConfirmPrompt) -> list[SessionEvent]:
        if self._active is None or self._active.step_id != action.step_id:
            return [
                Error(
                    step_id=action.step_id,
                    code="no_active_step",
                    message=f"Step '{action.step_id}' is not active",
                )
            ]
        runner = self._runners[action.step_id]
        events = runner.on_prompt(self._active, action.prompt_id, action.response)
        is_cancel = action.response.lower() in ("cancel", "abort", "no")
        has_error = any(isinstance(e, Error) for e in events)
        if (is_cancel or has_error) and not self._active.ready_to_commit:
            if hasattr(runner, "on_cancel"):
                runner.on_cancel()
            self._active = None
        return events

    def _handle_cancel(self, action: CancelStep) -> list[SessionEvent]:
        if self._active is None or self._active.step_id != action.step_id:
            return [
                Error(
                    step_id=action.step_id,
                    code="no_active_step",
                    message=f"Step '{action.step_id}' is not active",
                )
            ]
        runner = self._runners.get(action.step_id)
        if runner is not None and hasattr(runner, "on_cancel"):
            runner.on_cancel()
        prior = self._active.prior_state
        self._active = None
        return [
            StepStateChanged(
                step_id=action.step_id,
                old_state=prior.value,
                new_state=prior.value,
            )
        ]

    def _handle_commit(self, action: CommitResult) -> list[SessionEvent]:
        if self._active is None or self._active.step_id != action.step_id:
            return [
                Error(
                    step_id=action.step_id,
                    code="no_active_step",
                    message=f"Step '{action.step_id}' is not active",
                )
            ]
        ctx = self._active
        if not ctx.ready_to_commit:
            return [
                Error(
                    step_id=action.step_id,
                    code="not_ready_to_commit",
                    message=f"Step '{action.step_id}' has not completed preview",
                )
            ]

        # Write proposed parameters only at commit time.
        for name, val in ctx.proposed_params.items():
            self.transport.set_param(name, val)

        new_fp: int | None = None
        if action.step_id != NOOP_TEST_STEP_ID:
            spec = self.dag.spec(action.step_id)
            if spec.fingerprint_param is not None:
                merged = dict(ctx.initial_params)
                merged.update(ctx.proposed_params)
                new_fp = compute_step_fingerprint(spec.fingerprint_param, merged)
                self.transport.set_param(spec.fingerprint_param, new_fp)

        # ADR-0020: step counts as committed only once parameter_status.unsaved == 0.
        if not self.transport.wait_flash_saved(timeout_s=self.flash_timeout_s):
            return [
                Error(
                    step_id=action.step_id,
                    code="flash_save_timeout",
                    message="MCU did not report parameter_status.unsaved == 0 before timeout",
                )
            ]

        runner = self._runners.get(action.step_id)
        if runner is not None and hasattr(runner, "on_commit"):
            try:
                runner.on_commit(ctx)
            except (OSError, ValueError) as exc:
                return [
                    Error(
                        step_id=action.step_id,
                        code="commit_failed",
                        message=str(exc),
                    )
                ]

        self._active = None
        events: list[SessionEvent] = []
        if action.step_id == NOOP_TEST_STEP_ID:
            events.append(
                StepStateChanged(
                    step_id=action.step_id,
                    old_state=ctx.prior_state.value,
                    new_state=StepState.VALID.value,
                )
            )
            return events

        before = self.dag.states()
        self.dag.mark_valid(action.step_id, fingerprint=new_fp)
        for sid in self.dag.step_ids:
            old = before[sid]
            new = self.dag.state(sid)
            if old != new or sid == action.step_id:
                events.append(
                    StepStateChanged(
                        step_id=sid,
                        old_state=old.value,
                        new_state=new.value,
                        missing_upstreams=tuple(self.dag.missing_upstreams(sid)),
                    )
                )
        return events
