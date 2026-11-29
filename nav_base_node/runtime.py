"""Dora runtime for NavBaseNode — the piece that makes it a runnable dora node.

Kept separate from node.py so the verb logic stays import-light and unit-testable
without a dora runtime. The loop here is verifiable too: `handle_request`,
`on_event`, `publish_state_once`, `tick_watchdog_once` and `poll_dora_nav_once`
all run against a ``DoraNodeLike`` fake plus the real ``DoraNavBridge`` talking to
``fake_dora_nav`` over UDP. Only `main()` touches the
real `dora.Node()` (needs a running dora daemon) and is the single
unverified-by-unit-test seam.

Dora Nav integration: no dora topics. Dora Nav runs in its own dataflow (with
its own dora version) and serves its navigation interface v1 on a loopback UDP
port; verbs reach it through the node's NavBridge (``DORA_NAV_API``, default
``127.0.0.1:9999``). The only dora input is ``cmd_request``. Threading mirrors
the agibot-a2 reference: cmd_request events arrive serially on the main thread;
three daemon workers publish the ``state`` stream (5 Hz), tick the watchdog
(10 Hz) and poll Dora Nav's status (5 Hz).
"""
from __future__ import annotations

import json
import logging
import os
import threading
from typing import Any, Protocol

import pyarrow as pa

from nav_base_node._envelope import (
    InvalidEnvelope,
    build_cmd_response,
    error_response_for_raw,
    parse_cmd_request,
)
from nav_base_node.dora_nav_api import DEFAULT_ADDR, NavApiClient
from nav_base_node.nav_bridge import DoraNavBridge
from nav_base_node.node import NavBaseNode

logger = logging.getLogger(__name__)

STATE_PERIOD_S = 0.2  # 5 Hz state stream
WATCHDOG_PERIOD_S = 0.1  # 10 Hz watchdog tick
STATUS_PERIOD_S = 0.2  # 5 Hz Dora Nav status poll


class DoraNodeLike(Protocol):
    def send_output(self, output_id: str, data: Any) -> None: ...


def _decode_value(value: Any) -> Any:
    """Decode a dora INPUT value (pyarrow array of one JSON item) to a Python
    object (a dict for cmd_request envelopes)."""
    try:
        decoded = value.to_pylist() if hasattr(value, "to_pylist") else list(value)
    except Exception:
        logger.exception("failed to read dora input value")
        return None
    if not decoded:
        return None
    first = decoded[0]
    if isinstance(first, str):
        try:
            return json.loads(first)
        except (json.JSONDecodeError, ValueError):
            logger.exception("failed to decode JSON value")
            return None
    return first


def _emit(dora_node: DoraNodeLike, output_id: str, payload: Any) -> None:
    dora_node.send_output(output_id, pa.array([json.dumps(payload)]))


def _as_event_dict(event: Any) -> dict[str, Any]:
    """Normalize a dora event to a dict.

    The custom dora fork yields dict events; stock ``dora-rs`` yields a
    subscript-only ``PyEvent`` (no ``.get``). Coerce the latter so the event
    loop works on both. Dicts pass through unchanged.
    """
    if isinstance(event, dict):
        return event
    out: dict[str, Any] = {}
    for key in ("type", "id", "value", "metadata", "error"):
        try:
            out[key] = event[key]
        except Exception:  # noqa: BLE001
            out[key] = None
    return out


class NavBaseRuntime:
    """Binds a NavBaseNode to a dora node: dispatches cmd_request → cmd_response,
    polls Dora Nav's status, and streams state + safety events."""

    def __init__(self, node: NavBaseNode) -> None:
        self._node = node
        self._started = False
        self._stop_event = threading.Event()
        self._workers: list[threading.Thread] = []

    # ---- request handling (pure: dict in, dict out) ----

    def handle_request(self, envelope: dict[str, Any]) -> dict[str, Any]:
        try:
            req = parse_cmd_request(envelope)
        except InvalidEnvelope as exc:
            return error_response_for_raw(envelope, "INVALID_PARAMS", str(exc))
        result = self._node.dispatch(req.verb, req.params)
        return build_cmd_response(
            req,
            ok=bool(result.get("ok", False)),
            code=str(result.get("code", "0")),
            data=result.get("data"),
            msg=str(result.get("msg", "")),
        )

    # ---- dora event loop ----

    def on_event(self, event: dict[str, Any], dora_node: DoraNodeLike) -> bool:
        """Process one dora event. Returns False when the loop should stop."""
        event = _as_event_dict(event)
        etype = event.get("type")
        if etype == "STOP":
            return False
        if etype != "INPUT":
            return True
        if event.get("id") != "cmd_request":
            return True
        envelope = _decode_value(event.get("value"))
        if not isinstance(envelope, dict):
            return True
        target = envelope.get("target")
        if target is not None and target != self._node.robot_id:
            return True
        _emit(dora_node, "cmd_response", self.handle_request(envelope))
        return True

    # ---- streams (one-shot; exposed for deterministic testing) ----

    def publish_state_once(self, dora_node: DoraNodeLike) -> None:
        _emit(dora_node, "state", self._node.state_snapshot())
        for ev in self._node.drain_safety_events():
            _emit(dora_node, "safety_event", ev)

    def tick_watchdog_once(self, dora_node: DoraNodeLike) -> None:
        watchdog = getattr(self._node, "_watchdog", None)
        if watchdog is not None:
            # A fired deadman latches estop, cancels the Dora Nav goal and queues a
            # safety event; relay the event promptly.
            watchdog.tick()
        for ev in self._node.drain_safety_events():
            _emit(dora_node, "safety_event", ev)

    def poll_dora_nav_once(self) -> None:
        self._node.poll_dora_nav()

    # ---- lifecycle ----

    def start(self, dora_node: DoraNodeLike) -> None:
        if self._started:
            return
        _emit(dora_node, "capabilities", self._node.capabilities_advert())
        self._stop_event.clear()
        self._workers = [
            threading.Thread(
                target=self._state_loop, args=(dora_node,),
                name="nav-base-state-loop", daemon=True,
            ),
            threading.Thread(
                target=self._watchdog_loop, args=(dora_node,),
                name="nav-base-watchdog-loop", daemon=True,
            ),
            threading.Thread(
                target=self._status_loop, name="nav-base-dora-nav-status", daemon=True,
            ),
        ]
        for t in self._workers:
            t.start()
        self._started = True

    def stop(self) -> None:
        self._stop_event.set()
        for t in self._workers:
            t.join(timeout=2.0)
        self._workers = []
        self._started = False

    def _state_loop(self, dora_node: DoraNodeLike) -> None:
        while not self._stop_event.wait(STATE_PERIOD_S):
            try:
                self.publish_state_once(dora_node)
            except Exception:
                logger.exception("state loop iteration failed")

    def _watchdog_loop(self, dora_node: DoraNodeLike) -> None:
        while not self._stop_event.wait(WATCHDOG_PERIOD_S):
            try:
                self.tick_watchdog_once(dora_node)
            except Exception:
                logger.exception("watchdog loop iteration failed")

    def _status_loop(self) -> None:
        while not self._stop_event.wait(STATUS_PERIOD_S):
            try:
                self.poll_dora_nav_once()
            except Exception:
                logger.exception("Dora Nav status poll failed")


def build_node_from_env() -> NavBaseNode:
    """Construct + fully install a NavBaseNode (talking to Dora Nav) from env."""
    robot_id = os.environ.get("ROBOT_ID")
    if not robot_id:
        raise SystemExit("ROBOT_ID env var is required")
    client = NavApiClient(
        os.environ.get("DORA_NAV_API", DEFAULT_ADDR),
        timeout_s=float(os.environ.get("DORA_NAV_TIMEOUT_S", "1.0")),
    )
    node = NavBaseNode(
        robot_id=robot_id,
        waypoints_path=os.environ.get("WAYPOINTS_PATH", "load_path.yml"),
        heartbeat_timeout_ms=int(os.environ.get("HEARTBEAT_TIMEOUT_MS", "1000")),
        nav_bridge=DoraNavBridge(client),
    )
    node.install_common_verbs()
    node.install_motion_verbs()
    node.install_localization_verbs()
    logger.info("nav-base %s: Dora Nav navigation interface v1 at %s", robot_id, client.addr)
    return node


def main() -> int:
    """Dora entry point. Imports dora lazily so Mode C / unit tests never need it."""
    logging.basicConfig(level=os.environ.get("LOG_LEVEL", "INFO"))
    runtime = NavBaseRuntime(build_node_from_env())
    from dora import Node  # lazy: needs a running dora daemon

    dora_node = Node()
    try:
        runtime.start(dora_node)
        for event in dora_node:
            if not runtime.on_event(event, dora_node):
                break
    finally:
        runtime.stop()
    return 0
