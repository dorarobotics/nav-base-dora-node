"""NavBridge — between the SPEC verbs and Dora Nav's navigation interface v1.

Verb handlers call the bridge and get Dora Nav's answer back synchronously (a loopback
round trip, about a millisecond): a goal is accepted or refused (``not_armed``,
``estop_active``, ...) before the verb answers. The runtime polls Dora Nav's status into
the bridge (5 Hz); ``get_pose`` and the ``state`` stream read the latest view. Nothing is
shared with Dora Nav's dataflow: it runs on its own, with its own dora version (see
``dora_nav_api``).
"""
from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, Protocol

from nav_base_node.dora_nav_api import NavApiClient, NavApiError

logger = logging.getLogger(__name__)

FRESH_S = 2.0  # a status older than this (or a failed poll) means Dora Nav is not connected
UNREACHABLE = "unreachable"  # NavReply.result when Dora Nav did not answer


@dataclass(frozen=True)
class NavReply:
    """Dora Nav's answer to one command."""

    ok: bool
    # ok, not_armed, estop_active, gate_unknown, not_active, bad_request, ... or UNREACHABLE
    result: str
    reason: str = ""
    goal_id: str | None = None

    @classmethod
    def from_api(cls, reply: dict[str, Any]) -> NavReply:
        result = str(reply.get("result") or ("ok" if reply.get("ok") else "error"))
        goal_id = reply.get("goal_id")
        return cls(
            ok=result == "ok",
            result=result,
            reason=str(reply.get("reason") or ""),
            goal_id=str(goal_id) if goal_id else None,
        )

    @classmethod
    def unreachable(cls, why: str) -> NavReply:
        return cls(ok=False, result=UNREACHABLE, reason=why)


@dataclass(frozen=True)
class DoraNavView:
    """The latest status polled from Dora Nav, with how old it is."""

    status: dict[str, Any] | None  # the last status received; None = never
    age_s: float | None  # seconds since it was received
    error: str | None  # why the last poll failed; None when it succeeded

    @property
    def connected(self) -> bool:
        return self.error is None and self.age_s is not None and self.age_s <= FRESH_S

    def part(self, name: str) -> dict[str, Any] | None:
        """One part of the status (goal, pose, localization, gate, chassis), as last received."""
        value = (self.status or {}).get(name)
        return value if isinstance(value, dict) else None

    def pose(self) -> tuple[dict[str, Any] | None, str]:
        """``({"x", "y", "theta", "frame", "age_s"}, "")``, or ``(None, why)``."""
        if not self.connected:
            return None, self._why_not_connected()
        p = self.part("pose")
        if p is None:
            return None, "Dora Nav has no pose yet (is localization running?)"
        if "pose" in (self.status or {}).get("stale", []):
            return None, f"Dora Nav's pose is stale ({p.get('age_s')} s old)"
        try:
            return {
                "x": float(p["x"]),
                "y": float(p["y"]),
                "theta": float(p["yaw"]),
                "frame": str(p.get("frame") or "map"),
                "age_s": round(float(p.get("age_s") or 0.0) + (self.age_s or 0.0), 3),
            }, ""
        except (KeyError, TypeError, ValueError):
            return None, f"malformed pose from Dora Nav: {p!r}"

    def summary(self) -> dict[str, Any]:
        """The ``dora_nav`` section of the state stream."""
        status = self.status or {}
        gate = self.part("gate") or {}
        loc = self.part("localization")
        goal = self.part("goal")
        out: dict[str, Any] = {
            "connected": self.connected,
            "error": None if self.connected else self._why_not_connected(),
        }
        if not self.connected:
            return out
        out.update(
            robot_id=status.get("robot_id"),
            armed=gate.get("armed"),
            estop=gate.get("estop"),
            goal=None if goal is None else {k: goal.get(k) for k in ("id", "state", "reason")},
            localization=None if loc is None else {k: loc.get(k) for k in ("status", "reason")},
            stale=list(status.get("stale", [])),
        )
        return out

    def _why_not_connected(self) -> str:
        if self.error:
            return self.error
        if self.age_s is None:
            return "no status from Dora Nav yet"
        return f"last status from Dora Nav is {self.age_s:.1f} s old"


class NavBridge(Protocol):
    def send_goal(self, x: float, y: float, yaw: float) -> NavReply: ...
    def cancel(self) -> NavReply: ...
    def estop(self) -> NavReply: ...
    def set_initial_pose(self, x: float, y: float, yaw: float) -> NavReply: ...
    def poll_status(self) -> None: ...
    def view(self) -> DoraNavView: ...


class DoraNavBridge:
    """NavBridge over a NavApiClient (nav_command's application port)."""

    def __init__(
        self, client: NavApiClient, clock: Callable[[], float] = time.monotonic
    ) -> None:
        self._client = client
        self._clock = clock
        self._lock = threading.Lock()
        self._status: dict[str, Any] | None = None
        self._status_t: float | None = None
        self._error: str | None = None
        self._was_connected = False

    @property
    def addr(self) -> str:
        return self._client.addr

    def _call(self, fn: Callable[..., dict[str, Any]], *args: Any) -> NavReply:
        try:
            return NavReply.from_api(fn(*args))
        except NavApiError as exc:
            return NavReply.unreachable(str(exc))

    def send_goal(self, x: float, y: float, yaw: float) -> NavReply:
        return self._call(self._client.goal, x, y, yaw)

    def cancel(self) -> NavReply:
        return self._call(self._client.cancel)

    def estop(self) -> NavReply:
        reply = self._call(self._client.estop)
        if reply.result == UNREACHABLE:  # idempotent: one more try before giving up
            reply = self._call(self._client.estop)
        return reply

    def set_initial_pose(self, x: float, y: float, yaw: float) -> NavReply:
        return self._call(self._client.initial_pose, x, y, yaw)

    def poll_status(self) -> None:
        try:
            status = self._client.status()
        except NavApiError as exc:
            with self._lock:
                self._error = str(exc)
            if self._was_connected:
                logger.warning("lost Dora Nav: %s", exc)
                self._was_connected = False
            return
        with self._lock:
            self._status, self._status_t, self._error = status, self._clock(), None
        if not self._was_connected:
            logger.info(
                "connected to Dora Nav %s on %s", status.get("robot_id"), self._client.addr
            )
            self._was_connected = True

    def view(self) -> DoraNavView:
        with self._lock:
            status, t, error = self._status, self._status_t, self._error
        age = None if t is None else max(0.0, self._clock() - t)
        return DoraNavView(status=status, age_s=age, error=error)
