"""Hardware readiness checks for tablet commands."""

import math
import time


def require_hardware_ready(
    window, health, arm, ik="cal", *, allow_game=False
):
    import os

    if os.environ.get(
        "INNO_HARDWARE_COMMISSIONED", "0"
    ) != "1":
        raise RuntimeError("Hardware commissioning required")

    if arm not in (1, 2):
        raise RuntimeError("Invalid robot")

    if window.execution.currentText() != "Hardware":
        raise RuntimeError("Hardware mode not selected")

    if ik != "cal":
        raise RuntimeError("Hardware requires Calibrated IK")

    if (
        window.fault
        or window.cancelled
        or (window.running and not allow_game)
        or window.busy
        or window.restarting
        or window.worker.active
        or window.active_goals
    ):
        raise RuntimeError("Workcell busy or blocked")

    if not window.worker.ready:
        raise RuntimeError("Motion worker not ready")

    report = health.snapshot(window)

    for key in ("mega", "uno1", "uno2",
                "moveit", "controllers", "rviz"):
        if report.get(key) != "ready":
            raise RuntimeError(f"{key}: not ready")

    for name in ("robot1", "robot2"):
        state = report["arms"][name]
        hw = state.get("hardware") or {}

        if not state.get("feedback"):
            raise RuntimeError(f"{name}: stale joint feedback")

        if state.get("active"):
            raise RuntimeError(f"{name}: motion active")

        for key in ("serial", "home", "enabled"):
            if hw.get(key) is not True:
                raise RuntimeError(f"{name}: {key} not verified")

        if hw.get("busy") is not False:
            raise RuntimeError(f"{name}: hardware busy")

        if hw.get("cancelled") is not False:
            raise RuntimeError(f"{name}: cancellation state")

        q = state.get("q")
        position = hw.get("position")

        if not isinstance(q, (list, tuple)) or len(q) != 3:
            raise RuntimeError(f"{name}: invalid joints")

        if not isinstance(position, (list, tuple)) or len(position) != 3:
            raise RuntimeError(f"{name}: invalid motor counters")

        if not all(math.isfinite(x) for x in [*q, *position]):
            raise RuntimeError(f"{name}: invalid feedback")

        from .combined_motion import steps

        expected = steps(q)

        if max(abs(a-b) for a,b in zip(expected, position)) > 1:
            raise RuntimeError(f"{name}: hardware/model mismatch")

    return report


def require_hardware_restart(window, health):
    report = require_hardware_ready(
        window, health, 1, "cal"
    )

    if window.sim_stopping:
        raise RuntimeError("Cancellation still pending")

    if window.game.pending:
        raise RuntimeError("Unresolved chess move")

    for name in ("robot1", "robot2"):
        state = report["arms"][name]
        q = state["q"]

        if abs(q[0] - 0.125579) > 0.0001:
            raise RuntimeError(f"{name}: Z is not at HOME")

    return report
