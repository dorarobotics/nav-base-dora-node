#!/usr/bin/env python3
"""Mode B driver — a scripted octos stand-in.

Every tick: one robot.heartbeat, plus the next step of SCRIPT (None = just heartbeat).
"""
from __future__ import annotations

import json
import os
import uuid
from datetime import datetime, timezone
from typing import Any

import pyarrow as pa
from dora import Node

TARGET = os.environ.get("TARGET", "nav-base-demo")
EAST_45 = {"position": [2.0, 1.0, 0.0], "orientation": [0.0, 0.0, 0.3826834, 0.9238795]}

SCRIPT: list[tuple[str, dict[str, Any]] | None] = [
    ("robot.get_capabilities", {}),
    ("vendor.dora_nav.localization.get_pose", {}),
    ("vendor.dora_nav.base.go_to_pose", {"pose": EAST_45, "control_source": "cmd_driver"}),
    None,
    ("vendor.dora_nav.localization.get_pose", {}),
    None,
    None,
    ("vendor.dora_nav.localization.get_pose", {}),
    ("vendor.dora_nav.base.go_to_named", {"name": "charger", "control_source": "cmd_driver"}),
    None,
    ("vendor.dora_nav.base.stop", {}),
    ("vendor.dora_nav.localization.get_pose", {}),
    ("robot.estop", {"reason": "demo"}),
    ("vendor.dora_nav.base.go_to_pose", {"pose": EAST_45, "control_source": "cmd_driver"}),
]


def envelope(verb: str, params: dict[str, Any]) -> pa.Array:
    env = {
        "envelope_version": "1.0",
        "spec_version": "1.0.0",
        "verb": verb,
        "target": TARGET,
        "request_id": str(uuid.uuid4()),
        "ts": datetime.now(timezone.utc).isoformat(),
        "params": params,
    }
    return pa.array([json.dumps(env)])


def main() -> None:
    node = Node()
    step = 0
    for event in node:
        if event["type"] != "INPUT":
            continue
        node.send_output("cmd_request", envelope("robot.heartbeat", {}))
        if step < len(SCRIPT) and SCRIPT[step] is not None:
            verb, params = SCRIPT[step]  # type: ignore[misc]
            node.send_output("cmd_request", envelope(verb, params))
        step += 1


if __name__ == "__main__":
    main()
