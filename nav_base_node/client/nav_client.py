"""NavBaseClient — typed Mode C surface. Currently a thin holder for config + state.

To drive the base from Python without dora, talk to Dora Nav directly with
``nav_base_node.dora_nav_api.NavApiClient`` (its navigation interface v1, loopback
UDP on the robot): goal, cancel, estop, status, initial pose.
"""
from __future__ import annotations

from dataclasses import dataclass

from nav_base_node.dora_nav_api import DEFAULT_ADDR


@dataclass(frozen=True)
class NavConfig:
    robot_id: str
    waypoints_path: str = "load_path.yml"
    dora_nav_api: str = DEFAULT_ADDR


class NavBaseClient:
    def __init__(self, *, config: NavConfig) -> None:
        self.config = config
