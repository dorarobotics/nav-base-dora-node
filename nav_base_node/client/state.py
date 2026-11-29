"""Mode C state types — mirror what the dora `state` topic emits."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class NavState:
    robot_id: str
    pose: dict[str, Any] | None  # {"x", "y", "theta", "frame", "age_s"}
    nav_status: str | None  # Dora Nav's goal state: ACTIVE, SUCCEEDED, ABORTED, CANCELED
    estopped: bool
    estop_reason: str | None
    controller_holder: str | None
    dora_nav: dict[str, Any] | None = None  # connected, armed, estop, goal, localization, ...

    @classmethod
    def from_snapshot(cls, snap: dict[str, Any]) -> NavState:
        return cls(
            robot_id=snap["robot_id"],
            pose=snap.get("pose"),
            nav_status=snap.get("nav_status"),
            estopped=bool(snap["estopped"]),
            estop_reason=snap.get("estop_reason"),
            controller_holder=snap.get("controller_holder"),
            dora_nav=snap.get("dora_nav"),
        )
