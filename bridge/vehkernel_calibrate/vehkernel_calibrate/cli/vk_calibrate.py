# SPDX-License-Identifier: GPL-3.0-or-later
"""Interactive terminal CLI (`vk_calibrate`) for guided calibration (ADR-0030, spec 0019)."""

from __future__ import annotations

import argparse
import select
import sys
import time
from typing import Any

from vehkernel_calibrate.core.dag import CalibrationDag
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
    SessionEvent,
    StartStep,
    StepStateChanged,
)
from vehkernel_calibrate.routines import register_default_routines
from vehkernel_calibrate.transport.base import McuTransport
from vehkernel_calibrate.transport.direct_link import DirectLinkTransport


def format_status_table(dag: CalibrationDag) -> str:
    """Formats the calibration DAG as a human-readable status table."""
    lines = [
        f"{'STEP':<20} {'LVL':<4} {'STATE':<8} {'NOTES'}",
        "-" * 72,
    ]
    for sid in dag.step_ids:
        spec = dag.spec(sid)
        state = dag.state(sid)
        missing = dag.missing_upstreams(sid)
        notes = f"needs: {', '.join(missing)}" if missing else spec.description
        lines.append(f"{sid:<20} L{spec.level:<3} {state.value:<8} {notes}")
    return "\n".join(lines)


def _build_transport(args: argparse.Namespace) -> McuTransport:
    if args.transport == "direct":
        if args.serial:
            return DirectLinkTransport(
                serial_port=args.serial,
                serial_baud=args.baud,
                msg_dir=args.msg_dir,
            )
        host, _, port_str = args.udp.rpartition(":")
        return DirectLinkTransport(
            udp_host=host or "127.0.0.1",
            udp_port=int(port_str) if port_str else 14550,
            msg_dir=args.msg_dir,
        )
    if args.transport == "ros2":
        from vehkernel_calibrate.transport.ros2_bridge import Ros2BridgeTransport  # noqa: PLC0415

        return Ros2BridgeTransport(bridge_prefix=args.bridge_prefix)
    raise ValueError(f"Unknown transport: {args.transport}")


def _prompt_with_live_polling(
    session: CalibrationSession,
    prompt_text: str,
    input_fn: Any,
    output_fn: Any,
) -> str:
    """Reads a prompt response while continuously polling transport telemetry."""
    if input_fn is not input or not hasattr(session.transport, "poll"):
        return str(input_fn(prompt_text))
    try:
        stdin_fd = sys.stdin.fileno()
    except (AttributeError, OSError, ValueError):
        return str(input_fn(prompt_text))

    output_fn(prompt_text)
    last_status_at = 0.0
    wrote_live = False
    while True:
        session.transport.poll(0.02)
        now = time.monotonic()
        if now - last_status_at >= 0.2:
            live = session.live_status()
            if live:
                sys.stdout.write(f"\r  [live] {live}\033[K")
                sys.stdout.flush()
                wrote_live = True
            last_status_at = now
        ready, _, _ = select.select([stdin_fd], [], [], 0.03)
        if ready:
            line = sys.stdin.readline()
            if wrote_live:
                sys.stdout.write("\n")
                sys.stdout.flush()
            if line == "":
                raise EOFError
            return line.rstrip("\r\n")


def _run_step_interactive(
    session: CalibrationSession,
    step_id: str,
    input_fn: Any = input,
    output_fn: Any = print,
    auto_confirm: bool = False,
    options: dict[str, Any] | None = None,
) -> int:
    """Executes one step through the CalibrationSession event/action loop."""
    events: list[SessionEvent] = session.dispatch(StartStep(step_id=step_id, options=options or {}))
    while events:
        next_events: list[SessionEvent] = []
        for ev in events:
            if isinstance(ev, Error):
                output_fn(f"[error] {ev.code}: {ev.message}")
                if session.active_step == step_id:
                    session.dispatch(CancelStep(step_id=step_id))
                return 1
            if isinstance(ev, PromptUser):
                output_fn(f"[prompt] {ev.message}")
                default_opt = ev.options[0] if ev.options else "ok"
                if auto_confirm:
                    resp = default_opt
                else:
                    raw = _prompt_with_live_polling(
                        session,
                        f"  Choose ({'/'.join(ev.options)}, Enter='{default_opt}'): ",
                        input_fn,
                        output_fn,
                    )
                    resp = raw.strip() or default_opt
                if resp.lower() in ("cancel", "abort", "no", "q"):
                    session.dispatch(CancelStep(step_id=step_id))
                    output_fn(f"[aborted] Step '{step_id}' cancelled; MCU left unchanged.")
                    return 0
                next_events.extend(
                    session.dispatch(
                        ConfirmPrompt(step_id=step_id, prompt_id=ev.prompt_id, response=resp)
                    )
                )
            elif isinstance(ev, ProgressUpdate):
                pct = round(ev.progress * 100)
                output_fn(f"[progress {pct}%] {ev.message}")
            elif isinstance(ev, PreviewResult):
                output_fn(f"[preview] {ev.summary}")
                if auto_confirm:
                    ans = "y"
                else:
                    ans = input_fn("  Commit calibration result? [y/N]: ").strip().lower()
                if ans in ("y", "yes"):
                    next_events.extend(session.dispatch(CommitResult(step_id=step_id)))
                else:
                    session.dispatch(CancelStep(step_id=step_id))
                    output_fn(f"[aborted] Step '{step_id}' not committed; MCU left unchanged.")
                    return 0
            elif isinstance(ev, StepStateChanged):
                output_fn(f"[state] {ev.step_id}: {ev.old_state} -> {ev.new_state}")
        events = next_events
    return 0


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="vk_calibrate",
        description="Interactive guided calibration CLI for Vehkernel (ADR-0030, spec 0019).",
    )
    parser.add_argument(
        "--transport",
        choices=("ros2", "direct"),
        default="ros2",
        help="Transport backend: 'ros2' via vehkernel_bridge (default) or 'direct' via vklink.",
    )
    parser.add_argument("--udp", default="127.0.0.1:14550", help="UDP host:port for direct transport.")
    parser.add_argument("--serial", default=None, help="Serial device path for direct transport.")
    parser.add_argument("--baud", type=int, default=921600, help="Serial baud rate for direct transport.")
    parser.add_argument("--msg-dir", default=None, help="Path to generated vkmsg.py directory.")
    parser.add_argument("--bridge-prefix", default="/bridge", help="ROS2 Bridge node service prefix.")
    parser.add_argument("--vehicle", default=None, help="Vehicle profile name or .toml path (for L3 extrinsics).")
    parser.add_argument(
        "--mode",
        choices=("floor", "bench"),
        default=None,
        help="Motor calibration mode ('floor' or 'bench') for motor_id.",
    )
    parser.add_argument("--status", action="store_true", help="Print step status table and exit.")
    parser.add_argument("--step", default=None, help="Run a single step (e.g. 'gyro_bias') and exit.")
    parser.add_argument("--yes", action="store_true", help="Auto-confirm prompts (for non-interactive checks).")
    return parser.parse_args(argv)


def _step_options(args: argparse.Namespace) -> dict[str, Any]:
    opts: dict[str, Any] = {}
    if args.vehicle:
        opts["vehicle"] = args.vehicle
    if args.mode:
        opts["mode"] = args.mode
    return opts


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    transport = _build_transport(args)
    session = CalibrationSession(transport)
    register_default_routines(session)
    step_opts = _step_options(args)
    try:
        transport.connect()
        session.sync()
        if args.status:
            print(format_status_table(session.dag))
            return 0
        if args.step:
            return _run_step_interactive(session, args.step, auto_confirm=args.yes, options=step_opts)

        while True:
            print()
            print(format_status_table(session.dag))
            print(f"\nEnter a step id (or '{NOOP_TEST_STEP_ID}'), 'r' to refresh, or 'q' to quit:")
            choice = input("> ").strip()
            if choice in ("q", "quit", "exit"):
                return 0
            if choice in ("r", "refresh", ""):
                session.sync()
                continue
            _run_step_interactive(session, choice, auto_confirm=args.yes, options=step_opts)
    except (KeyboardInterrupt, EOFError):
        if session.active_step is not None:
            session.dispatch(CancelStep(step_id=session.active_step))
        print("\nAborted cleanly; MCU calibration state left unchanged.")
        return 130
    finally:
        transport.close()


if __name__ == "__main__":
    sys.exit(main())
