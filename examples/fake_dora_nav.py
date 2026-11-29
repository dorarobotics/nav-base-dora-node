#!/usr/bin/env python3
"""Stand-in for Dora Nav — a toy navigation interface v1 on 127.0.0.1:${DORA_NAV_PORT:-9999}.

On a real robot Dora Nav runs in its own dataflow and this node goes away; nav_base
reaches Dora Nav on the same port. See nav_base_node/fake_dora_nav.py.
"""
from __future__ import annotations

import os

from dora import Node

from nav_base_node.fake_dora_nav import FakeDoraNav


def main() -> None:
    fake = FakeDoraNav(
        port=int(os.environ.get("DORA_NAV_PORT", "9999")),
        robot_id=os.environ.get("DORA_NAV_ROBOT_ID", "fake_dora_nav"),
    ).start()
    print(f"fake Dora Nav on {fake.addr}, armed", flush=True)
    try:
        for event in Node():  # the tick input keeps the event stream open until STOP
            if event["type"] == "STOP":
                break
    finally:
        fake.stop()


if __name__ == "__main__":
    main()
