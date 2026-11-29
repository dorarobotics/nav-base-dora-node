"""A toy Dora Nav for simulation and tests: navigation interface v1 on a UDP port, a point robot.

Not Dora Nav: no map, no planner, no obstacles, no localization. It answers application-port
requests the way Dora Nav's ``nav_command`` does (a goal only while armed with no e-stop; ``arm``
and ``release`` refused; a new goal preempts the old one) and drives the robot straight to the goal.
Starts armed by default, as if a person at the robot had armed it.

    python -m nav_base_node.fake_dora_nav [--port 9999] [--robot-id fake_dora_nav] [--disarmed]

Test/simulation-only — not a runtime dependency.
"""
from __future__ import annotations

import argparse
import json
import logging
import math
import socket
import threading
import time
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from typing_extensions import Self  # typing.Self needs 3.11

logger = logging.getLogger(__name__)


def _finite(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class FakeDoraNav:
    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 0,
        *,
        robot_id: str = "fake_dora_nav",
        armed: bool = True,
        speed_mps: float = 0.5,
        auto_step: bool = True,
    ) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind((host, port))
        self.robot_id = robot_id
        self.armed = armed
        self.estop = False
        self.speed_mps = speed_mps
        self.auto_step = auto_step
        self.x = self.y = self.yaw = 0.0
        self.goal: dict[str, Any] | None = None
        self.requests: list[dict[str, Any]] = []  # every request received, for tests
        self._goal_seq = 0
        self._lock = threading.Lock()
        self._running = False
        self._thread: threading.Thread | None = None

    @property
    def addr(self) -> str:
        host, port = self._sock.getsockname()
        return f"{host}:{port}"

    # ---- lifecycle ----

    def start(self) -> FakeDoraNav:
        self._running = True
        self._thread = threading.Thread(target=self._serve, name="fake-dora-nav", daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._sock.close()

    def __enter__(self) -> Self:
        self.start()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.stop()

    def _serve(self) -> None:
        last = time.monotonic()
        self._sock.settimeout(0.02)
        while self._running:
            try:
                raw, peer = self._sock.recvfrom(65536)
            except TimeoutError:
                raw = b""
            except OSError:
                break
            if raw:
                reply = self.handle_raw(raw)
                try:
                    self._sock.sendto(json.dumps(reply).encode(), peer)
                except OSError:
                    pass
            now = time.monotonic()
            if self.auto_step:
                self.step(now - last)
            last = now

    # ---- the interface ----

    def handle_raw(self, raw: bytes) -> dict[str, Any]:
        try:
            request = json.loads(raw)
        except ValueError:
            request = None
        if not isinstance(request, dict):
            return {"v": 1, "id": None, "cmd": None, "result": "bad_request",
                    "reason": "not JSON", "ok": False}
        return self.handle(request)

    def handle(self, request: dict[str, Any]) -> dict[str, Any]:
        """The reply to one application-port request."""
        cmd = request.get("cmd")
        reply: dict[str, Any] = {"v": 1, "id": request.get("id"), "cmd": cmd}
        with self._lock:
            self.requests.append(dict(request))
            result, reason = self._apply(cmd, request, reply)
        reply.update(result=result, reason=reason, ok=result == "ok")
        return reply

    def _apply(
        self, cmd: Any, c: dict[str, Any], reply: dict[str, Any]
    ) -> tuple[str, str]:
        if cmd in ("arm", "release"):
            return "not_allowed", "arm and release belong to the people at the robot"
        if cmd == "goal":
            if not (_finite(c.get("x")) and _finite(c.get("y"))) or (
                "yaw" in c and not _finite(c["yaw"])
            ):
                return "bad_request", "goal needs finite x, y (and yaw)"
            if self.estop:
                return "estop_active", "the e-stop is latched"
            if not self.armed:
                return "not_armed", "the gate is not armed"
            self._end_goal("CANCELED", "preempted")
            self._goal_seq += 1
            gid = str(c.get("goal_id") or c.get("id") or f"g{self._goal_seq}")
            self.goal = {"id": gid, "state": "ACTIVE", "reason": "",
                         "x": float(c["x"]), "y": float(c["y"]),
                         "yaw": float(c["yaw"]) if "yaw" in c else None}
            reply["goal_id"] = gid
            return "ok", ""
        if cmd == "cancel":
            cancel_id = c.get("goal_id")
            active = self.goal if self.goal and self.goal["state"] == "ACTIVE" else None
            if cancel_id and (active is None or active["id"] != cancel_id):
                return "not_active", f"{cancel_id} is not the active goal"
            if self.armed:
                self._end_goal("CANCELED", "user")
            return "ok", ""
        if cmd == "estop":
            self.estop, self.armed = True, False
            self._end_goal("CANCELED", "estop")
            return "ok", ""
        if cmd == "disarm":
            self.armed = False
            self._end_goal("CANCELED", "disarm")
            return "ok", ""
        if cmd == "initialpose":
            if not all(_finite(c.get(k)) for k in ("x", "y", "yaw")):
                return "bad_request", "initialpose needs finite x, y, yaw"
            self.x, self.y, self.yaw = float(c["x"]), float(c["y"]), float(c["yaw"])
            return "ok", ""
        if cmd == "status":
            reply["status"] = self._status()
            return "ok", ""
        return "bad_request", f"unknown command {cmd!r}"

    def _end_goal(self, state: str, reason: str) -> None:
        if self.goal is not None and self.goal["state"] == "ACTIVE":
            self.goal = {**self.goal, "state": state, "reason": reason}

    def _status(self) -> dict[str, Any]:
        gate_reason = "estop" if self.estop else ("ok" if self.armed else "disarmed")
        goal = None
        if self.goal is not None:
            goal = {k: self.goal[k] for k in ("id", "state", "reason")}
            goal["age_s"] = 0.0
        return {
            "robot_id": self.robot_id,
            "time": time.time(),
            "goal": goal,
            "pose": {"x": self.x, "y": self.y, "yaw": self.yaw, "frame": "map", "age_s": 0.0},
            "localization": {"status": 0, "reason": "ok", "age_s": 0.0},
            "gate": {"armed": self.armed, "estop": self.estop, "reason": gate_reason,
                     "age_s": 0.0},
            "chassis": {"armed": self.armed, "reason": "armed" if self.armed else "disarmed",
                        "age_s": 0.0},
            "stale": [],
        }

    # ---- what a person at the robot does (Dora Nav's operator port) ----

    def operator(self, cmd: str) -> None:
        """``arm``, ``disarm``, ``estop`` or ``release``, as from the robot's own operator tools."""
        with self._lock:
            if cmd == "arm" and not self.estop:
                self.armed = True
            elif cmd == "release":
                self.estop = False
            elif cmd in ("disarm", "estop"):
                self._apply(cmd, {}, {})

    # ---- the robot ----

    def step(self, dt: float) -> None:
        """Move the robot ``dt`` seconds toward the active goal."""
        with self._lock:
            g = self.goal
            if g is None or g["state"] != "ACTIVE" or not self.armed or self.estop:
                return
            if self.drive(g, max(0.0, dt)):
                self.goal = {**g, "state": "SUCCEEDED", "reason": ""}

    def drive(self, goal: dict[str, Any], dt: float) -> bool:
        """Move ``x``, ``y``, ``yaw`` ``dt`` seconds toward ``goal`` (``x``, ``y``, ``yaw`` or
        None); True once it has arrived. Here: straight at ``speed_mps``, the goal's yaw on
        arrival. Override it for other kinematics; it runs with the lock held."""
        dx, dy = goal["x"] - self.x, goal["y"] - self.y
        dist = math.hypot(dx, dy)
        reach = self.speed_mps * dt
        if dist <= reach:
            self.x, self.y = goal["x"], goal["y"]
            if goal["yaw"] is not None:
                self.yaw = goal["yaw"]
            return True
        self.x += dx / dist * reach
        self.y += dy / dist * reach
        self.yaw = math.atan2(dy, dx)
        return False


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0] if __doc__ else None)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9999)
    ap.add_argument("--robot-id", default="fake_dora_nav")
    ap.add_argument("--disarmed", action="store_true", help="start disarmed (goals refused)")
    ap.add_argument("--speed", type=float, default=0.5, help="m/s")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO)
    fake = FakeDoraNav(a.host, a.port, robot_id=a.robot_id, armed=not a.disarmed,
                       speed_mps=a.speed).start()
    logger.info("fake Dora Nav %s on %s (armed=%s)", a.robot_id, fake.addr, fake.armed)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        fake.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
