"""Client of Dora Nav's navigation interface v1 (the application port of its ``nav_command`` node).

Dora Nav and nav-base run in separate dataflows, each with its own dora version, and meet
only on this interface: one JSON request per UDP datagram to ``127.0.0.1:9999`` on the
robot, one JSON reply back (contract: ``docs/NAV_API.md`` in Dora Nav). Standard library
only; no dora import.

The application port takes ``goal``, ``cancel``, ``estop``, ``disarm``, ``status`` and
``initialpose``. ``arm`` and ``release`` (of an e-stop) are refused there
(``not_allowed``): they belong to the people at the robot.

    api = NavApiClient("127.0.0.1:9999")
    r = api.goal(1.0, 0.5, yaw=0.0)     # r["result"]: ok / not_armed / estop_active / gate_unknown
    api.status()["goal"]                # {"id", "state", "reason", ...}; state: ACTIVE,
                                        # SUCCEEDED, ABORTED or CANCELED
    api.cancel(); api.estop()
"""
from __future__ import annotations

import itertools
import json
import math
import os
import socket
import time
from typing import Any

DEFAULT_ADDR = "127.0.0.1:9999"
TERMINAL_STATES = frozenset({"SUCCEEDED", "ABORTED", "CANCELED"})


class NavApiError(RuntimeError):
    """Dora Nav did not answer: nothing listens on the port, or no reply came within the timeout."""


def parse_addr(text: str) -> tuple[str, int]:
    """``"host:port"`` -> ``(host, port)``."""
    host, sep, port = text.strip().rpartition(":")
    if not sep or not host or not port.isdigit() or not 0 < int(port) < 65536:
        raise ValueError(f"expected host:port, got {text!r}")
    return host, int(port)


def _finite(value: float, name: str) -> float:
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{name} must be a finite number, got {value!r}")
    return out


def _decode(raw: bytes) -> dict[str, Any] | None:
    try:
        reply = json.loads(raw)
    except ValueError:
        return None
    return reply if isinstance(reply, dict) else None


class NavApiClient:
    """Blocking request/reply client. Thread-safe: every request uses its own socket."""

    def __init__(self, addr: str = DEFAULT_ADDR, timeout_s: float = 1.0) -> None:
        self.host, self.port = parse_addr(addr)
        self.timeout_s = float(timeout_s)
        self._ids = itertools.count(1)
        self._prefix = f"nb{os.getpid() % 100000}"

    @property
    def addr(self) -> str:
        return f"{self.host}:{self.port}"

    def request(self, cmd: str, **fields: Any) -> dict[str, Any]:
        """Send one request; return Dora Nav's reply. Raises NavApiError when nothing answers."""
        rid = f"{self._prefix}-{next(self._ids)}"
        data = json.dumps({**fields, "cmd": cmd, "id": rid}).encode()
        deadline = time.monotonic() + self.timeout_s
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            try:
                # Connected: a closed port fails at once ("connection refused"), no timeout wait.
                sock.connect((self.host, self.port))
                sock.send(data)
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    sock.settimeout(remaining)
                    reply = _decode(sock.recv(65536))
                    if reply is not None and reply.get("id") == rid:
                        return reply
            except TimeoutError:
                pass
            except OSError as exc:
                raise NavApiError(f"Dora Nav not reachable on {self.addr} ({cmd}): {exc}") from None
        raise NavApiError(
            f"no reply from Dora Nav on {self.addr} within {self.timeout_s:g} s ({cmd})"
        )

    def goal(
        self, x: float, y: float, yaw: float | None = None, goal_id: str | None = None
    ) -> dict[str, Any]:
        fields: dict[str, Any] = {"x": _finite(x, "x"), "y": _finite(y, "y")}
        if yaw is not None:
            fields["yaw"] = _finite(yaw, "yaw")
        if goal_id:
            fields["goal_id"] = goal_id
        return self.request("goal", **fields)

    def cancel(self, goal_id: str | None = None) -> dict[str, Any]:
        return self.request("cancel", **({"goal_id": goal_id} if goal_id else {}))

    def estop(self) -> dict[str, Any]:
        return self.request("estop")

    def disarm(self) -> dict[str, Any]:
        return self.request("disarm")

    def initial_pose(self, x: float, y: float, yaw: float) -> dict[str, Any]:
        return self.request(
            "initialpose", x=_finite(x, "x"), y=_finite(y, "y"), yaw=_finite(yaw, "yaw")
        )

    def status(self) -> dict[str, Any]:
        """Dora Nav's status: goal, pose, localization, gate, chassis, stale.

        Raises NavApiError when there is none."""
        reply = self.request("status")
        status = reply.get("status")
        if not reply.get("ok") or not isinstance(status, dict):
            why = f"{reply.get('result')} {reply.get('reason', '')}".rstrip()
            raise NavApiError(f"status refused by Dora Nav: {why}")
        return status
