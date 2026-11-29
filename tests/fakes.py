"""Test doubles for NavBridge — let unit tests run without Dora Nav."""
from __future__ import annotations

import socket
from typing import Any

from nav_base_node.nav_bridge import DoraNavView, NavReply


def dora_nav_status(
    *,
    goal: tuple[str, str] | None = None,
    pose: tuple[float, float, float] | None = (1.0, 2.0, 0.5),
    armed: bool = True,
    estop: bool = False,
    stale: tuple[str, ...] = (),
) -> dict[str, Any]:
    """A Dora Nav status (navigation interface v1); goal = (id, state)."""
    return {
        "robot_id": "fake",
        "time": 0.0,
        "goal": None if goal is None else {"id": goal[0], "state": goal[1], "reason": "",
                                           "age_s": 0.1},
        "pose": None if pose is None else {"x": pose[0], "y": pose[1], "yaw": pose[2],
                                           "frame": "map", "age_s": 0.02},
        "localization": {"status": 0, "reason": "ok", "age_s": 0.05},
        "gate": {"armed": armed, "estop": estop, "reason": "estop" if estop else "ok",
                 "age_s": 0.03},
        "chassis": {"armed": armed, "reason": "armed", "age_s": 0.04},
        "stale": list(stale),
    }


def closed_udp_port() -> int:
    """A loopback UDP port nobody listens on."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return int(port)


class FakeNavBridge:
    """Records the commands verbs send; the replies and the polled status are set by the test."""

    def __init__(self) -> None:
        self.goals: list[tuple[float, float, float]] = []
        self.cancels = 0
        self.estops = 0
        self.initial_poses: list[tuple[float, float, float]] = []
        self.polls = 0
        self.goal_reply: NavReply | None = None  # None: accept, goal_id g<n>
        self.reply = NavReply(ok=True, result="ok")  # cancel / estop / initial pose
        self._view = DoraNavView(status=None, age_s=None, error=None)

    def send_goal(self, x: float, y: float, yaw: float) -> NavReply:
        self.goals.append((x, y, yaw))
        if self.goal_reply is None:
            return NavReply(ok=True, result="ok", goal_id=f"g{len(self.goals)}")
        return self.goal_reply

    def cancel(self) -> NavReply:
        self.cancels += 1
        return self.reply

    def estop(self) -> NavReply:
        self.estops += 1
        return self.reply

    def set_initial_pose(self, x: float, y: float, yaw: float) -> NavReply:
        self.initial_poses.append((x, y, yaw))
        return self.reply

    def poll_status(self) -> None:
        self.polls += 1

    def view(self) -> DoraNavView:
        return self._view

    # test controls
    def set_status(self, status: dict[str, Any], age_s: float = 0.0) -> None:
        self._view = DoraNavView(status=status, age_s=age_s, error=None)

    def set_unreachable(self, why: str = "no reply from Dora Nav") -> None:
        self._view = DoraNavView(status=self._view.status, age_s=self._view.age_s, error=why)
