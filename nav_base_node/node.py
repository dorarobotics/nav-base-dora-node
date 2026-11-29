"""NavBaseNode — SPEC-V1 verbs on top of Dora Nav's navigation interface v1.

Verb -> Dora Nav (application port, see ``dora_nav_api``):

- ``vendor.dora_nav.base.go_to_pose`` / ``go_to_named`` -> ``goal`` (accepted or refused
  before the verb answers)
- ``vendor.dora_nav.base.stop`` -> ``cancel`` (the goal ends CANCELED; the base stops and
  stays armed)
- ``robot.estop`` -> ``estop`` (Dora Nav stops and disarms; only a person at the robot releases it)
- heartbeat timeout during a goal -> ``cancel``, and nav-base latches its own estop
- ``vendor.dora_nav.localization.get_pose`` -> the polled status' pose
- ``vendor.dora_nav.localization.set_initial_pose`` -> ``initialpose``

A goal is a motion: it holds the controller slot and arms the heartbeat watchdog until Dora Nav
reports it ended (SUCCEEDED / ABORTED / CANCELED, or replaced by another goal).
"""
from __future__ import annotations

import logging
import threading
from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, cast

from nav_base_node._pose import planar_pose, waypoint_pose
from nav_base_node._watchdog import HeartbeatWatchdog
from nav_base_node.controller_guard import ControllerBusy, ControllerGuard
from nav_base_node.dora_nav_api import TERMINAL_STATES

if TYPE_CHECKING:
    from nav_base_node.nav_bridge import NavBridge, NavReply
    from nav_base_node.waypoints import Waypoints

logger = logging.getLogger(__name__)


def _same_goal(status_goal_id: str, sent_goal_id: str) -> bool:
    """Dora Nav's goal_resume resends a goal as ``<id>-r<n>``: still the same goal."""
    if status_goal_id == sent_goal_id:
        return True
    suffix = status_goal_id[len(sent_goal_id):]
    return status_goal_id.startswith(sent_goal_id) and suffix[:2] == "-r" and suffix[2:].isdigit()


@dataclass
class _Motion:
    goal_id: str
    holder: str  # the control_source holding the controller slot
    seen: bool = False  # whether Dora Nav's status has shown this goal yet


class NavBaseNode:
    """Spec-conforming dora node. Verbs are dispatched by name in `dispatch`."""

    def __init__(
        self,
        *,
        robot_id: str,
        waypoints_path: str = "load_path.yml",
        heartbeat_timeout_ms: int = 1000,
        nav_bridge: NavBridge | None = None,
    ) -> None:
        self.robot_id = robot_id
        self.waypoints_path = waypoints_path
        self.heartbeat_timeout_ms = heartbeat_timeout_ms
        self._verbs: dict[str, Callable[..., Any]] = {}
        self.is_estopped: bool = False
        self.estop_reason: str | None = None
        self._guard = ControllerGuard()
        self._bridge = nav_bridge
        self._safety_events: list[dict[str, Any]] = []
        self._state_seq = 0
        self._safety_seq = 0
        self._seq_lock = threading.Lock()
        self._motion: _Motion | None = None
        self._motion_lock = threading.RLock()
        self._dora_nav_estop = False  # last e-stop state seen in Dora Nav's status

    def _queue_safety_event(self, payload: dict[str, Any]) -> None:
        with self._seq_lock:
            self._safety_seq += 1
            self._safety_events.append({**payload, "seq": self._safety_seq})

    def register_verb(self, name: str, handler: Callable[..., Any]) -> None:
        if name in self._verbs:
            raise ValueError(f"verb already registered: {name}")
        self._verbs[name] = handler

    def dispatch(self, verb: str, args: dict[str, Any]) -> dict[str, Any]:
        if verb not in self._verbs:
            return {"ok": False, "code": "INVALID_PARAMS", "msg": f"unknown verb: {verb}"}
        try:
            return cast(dict[str, Any], self._verbs[verb](**args))
        except TypeError as e:
            # Missing/extra/wrong-typed args reach the handler via **args; surface
            # them as a clean INVALID_PARAMS envelope instead of crashing the loop.
            return {"ok": False, "code": "INVALID_PARAMS", "msg": f"bad arguments for {verb}: {e}"}

    def install_common_verbs(self) -> None:
        """Register the four SPEC-V1 §8.1 common verbs."""
        self._watchdog = HeartbeatWatchdog(
            timeout_s=self.heartbeat_timeout_ms / 1000.0,
            on_timeout=self._on_heartbeat_timeout,
        )
        self.register_verb("robot.heartbeat", self._verb_heartbeat)
        self.register_verb("robot.estop", self._verb_estop)
        self.register_verb("robot.release_control", self._verb_release_control)
        self.register_verb("robot.get_capabilities", self._verb_get_capabilities)

    def install_motion_verbs(self) -> None:
        """Register vendor.dora_nav.base motion verbs.

        There is no ``set_velocity``: Dora Nav's navigation interface does not take velocity
        commands (manual driving goes through the robot vendor's own direct-control node).
        """
        if self._bridge is None:
            raise ValueError("nav_bridge required to install motion verbs")
        self.register_verb("vendor.dora_nav.base.go_to_pose", self._verb_go_to_pose)
        self.register_verb("vendor.dora_nav.base.go_to_named", self._verb_go_to_named)
        self.register_verb("vendor.dora_nav.base.stop", self._verb_stop)

    def install_localization_verbs(self) -> None:
        """Register vendor.dora_nav.localization verbs."""
        if self._bridge is None:
            raise ValueError("nav_bridge required")
        self.register_verb("vendor.dora_nav.localization.get_pose", self._verb_get_pose)
        self.register_verb(
            "vendor.dora_nav.localization.set_initial_pose", self._verb_set_initial_pose
        )

    # ---- common verbs ----

    def _verb_heartbeat(self) -> dict[str, Any]:
        self._watchdog.heartbeat()
        return {"ok": True, "code": "0"}

    def _on_heartbeat_timeout(self, _t: float) -> None:
        # Deadman fired during a goal: latch estop and bring the base to rest. Dora Nav gets
        # a cancel (a controlled stop; its gate stays armed), not an e-stop: only robot.estop
        # does that.
        logger.warning("heartbeat timeout on %s — engaging estop", self.robot_id)
        self.is_estopped = True
        self.estop_reason = "heartbeat_timeout"
        self._end_motion()
        if self._bridge is not None:
            reply = self._bridge.cancel()
            if not reply.ok:
                logger.error("heartbeat timeout: Dora Nav did not take the cancel: %s %s",
                             reply.result, reply.reason)
        self._queue_safety_event(
            {"kind": "heartbeat_timeout", "robot_id": self.robot_id}
        )

    def _verb_estop(self, *, reason: str = "unspecified") -> dict[str, Any]:
        self.is_estopped = True
        self.estop_reason = reason
        self._end_motion()
        self._queue_safety_event({"kind": "estop", "reason": reason})
        if self._bridge is None:
            return {"ok": True, "code": "0"}
        # A latched flag is not enough for a mobile base: e-stop Dora Nav too.
        reply = self._bridge.estop()
        if not reply.ok:
            logger.error("estop: Dora Nav did not confirm its e-stop: %s %s",
                         reply.result, reply.reason)
            return {
                "ok": False,
                "code": "VENDOR_ERROR",
                "msg": "estop latched in nav-base, but Dora Nav did not confirm its e-stop: "
                f"{reply.result} {reply.reason}".rstrip(),
                "data": {"dora_nav_result": reply.result},
            }
        return {"ok": True, "code": "0"}

    def _verb_release_control(self, *, control_source: str = "") -> dict[str, Any]:
        self._guard.release(control_source)
        self._watchdog.disarm()
        return {"ok": True, "code": "0"}

    def capabilities_advert(self) -> dict[str, Any]:
        """The SPEC-V1 advert published on the `capabilities` stream.

        Commands are a list of ``{"verb", "safety_tier"}`` objects — the shape the
        octos bridge consumes (it reads ``advert["commands"][*]["verb"]``). A flat
        verb-name list is NOT recognized by the bridge. The bridge's heartbeat runner
        reads ``advert["safety"]["heartbeat_timeout_ms"]`` and, when it is > 0, keeps
        the deadman alive at half that period; the top-level copy is kept for older
        readers.
        """
        return {
            "spec_version": "1.0.0",
            "vendor": "dora_nav",
            "model": "base",
            "robot_id": self.robot_id,
            "heartbeat_timeout_ms": self.heartbeat_timeout_ms,
            "safety": {"heartbeat_timeout_ms": self.heartbeat_timeout_ms},
            "commands": [
                {"verb": verb, "safety_tier": "emergency_override"}
                for verb in sorted(self._verbs.keys())
            ],
            "streams": ["state", "capabilities", "safety_event"],
        }

    def _verb_get_capabilities(self) -> dict[str, Any]:
        return {"ok": True, "code": "0", "data": self.capabilities_advert()}

    # ---- motion ----

    def _estopped(self) -> dict[str, Any]:
        return {
            "ok": False,
            "code": "VENDOR_ERROR",
            "msg": f"node is estopped: {self.estop_reason}",
        }

    @staticmethod
    def _refused(what: str, reply: NavReply) -> dict[str, Any]:
        detail = f"{reply.result} ({reply.reason})" if reply.reason else reply.result
        return {
            "ok": False,
            "code": "VENDOR_ERROR",
            "msg": f"Dora Nav refused the {what}: {detail}",
            "data": {"dora_nav_result": reply.result},
        }

    def _verb_go_to_pose(
        self, *, pose: dict[str, Any], control_source: str = ""
    ) -> dict[str, Any]:
        if self.is_estopped:
            return self._estopped()
        try:
            x, y, yaw = planar_pose(pose)
        except ValueError as e:
            return {"ok": False, "code": "INVALID_PARAMS", "msg": str(e)}
        return self._send_goal(x, y, yaw, control_source)

    def _load_waypoints(self) -> Waypoints | None:
        from nav_base_node.waypoints import load_waypoints

        try:
            return load_waypoints(self.waypoints_path)
        except FileNotFoundError:
            return None

    def _verb_go_to_named(
        self, *, name: str, control_source: str = ""
    ) -> dict[str, Any]:
        if self.is_estopped:
            return self._estopped()
        wp = self._load_waypoints()
        if wp is None:
            return {
                "ok": False,
                "code": "INVALID_PARAMS",
                "msg": f"waypoints file not found: {self.waypoints_path}",
            }
        try:
            x, y, yaw = waypoint_pose(wp.lookup(name))
        except KeyError as e:
            return {"ok": False, "code": "INVALID_PARAMS", "msg": str(e)}
        except ValueError as e:
            return {"ok": False, "code": "INVALID_PARAMS", "msg": f"waypoint {name!r}: {e}"}
        return self._send_goal(x, y, yaw, control_source)

    def _send_goal(
        self, x: float, y: float, yaw: float, control_source: str
    ) -> dict[str, Any]:
        assert self._bridge is not None
        with self._motion_lock:
            held_before = self._guard.holder is not None
            try:
                self._guard.acquire(control_source)
            except ControllerBusy as e:
                return {"ok": False, "code": "CONTROLLER_BUSY", "msg": str(e)}
            reply = self._bridge.send_goal(x, y, yaw)
            if not reply.ok:
                if not held_before:
                    self._guard.release(control_source)
                return self._refused("goal", reply)
            # A new goal replaces the one nav-base was watching (Dora Nav preempts it).
            self._motion = _Motion(goal_id=reply.goal_id or "", holder=control_source)
            self._watchdog.arm()
        return {"ok": True, "code": "0", "data": {"goal_id": reply.goal_id}}

    def _end_motion(self) -> None:
        """The goal is over: free the controller slot and disarm the deadman."""
        with self._motion_lock:
            if self._motion is not None:
                self._guard.release(self._motion.holder)
                self._motion = None
            self._watchdog.disarm()

    def _verb_stop(self) -> dict[str, Any]:
        # stop is privileged: works even during estop, ignores controller lock.
        assert self._bridge is not None
        reply = self._bridge.cancel()
        if not reply.ok:
            return self._refused("cancel", reply)
        return {"ok": True, "code": "0"}

    # ---- localization ----

    def _verb_get_pose(self) -> dict[str, Any]:
        assert self._bridge is not None
        pose, why = self._bridge.view().pose()
        if pose is None:
            return {"ok": False, "code": "VENDOR_ERROR", "msg": f"no pose: {why}"}
        return {"ok": True, "code": "0", "data": {"pose": pose}}

    def _verb_set_initial_pose(self, *, pose: dict[str, Any]) -> dict[str, Any]:
        assert self._bridge is not None
        try:
            x, y, yaw = planar_pose(pose)
        except ValueError as e:
            return {"ok": False, "code": "INVALID_PARAMS", "msg": str(e)}
        reply = self._bridge.set_initial_pose(x, y, yaw)
        if not reply.ok:
            return self._refused("initial pose", reply)
        return {"ok": True, "code": "0"}

    # ---- Dora Nav status ----

    def poll_dora_nav(self) -> None:
        """One status poll (the runtime calls this at 5 Hz), then act on what it shows."""
        if self._bridge is None:
            return
        self._bridge.poll_status()
        self.observe_dora_nav()

    def observe_dora_nav(self) -> None:
        """End the watched goal when Dora Nav reports it ended or replaced, and turn an e-stop
        raised on Dora Nav's side (a person at the robot, the chassis) into a safety event."""
        if self._bridge is None:
            return
        view = self._bridge.view()
        if not view.connected:
            return
        gate = view.part("gate") or {}
        estop = bool(gate.get("estop"))
        if estop and not self._dora_nav_estop and not self.is_estopped:
            self._queue_safety_event(
                {"kind": "estop", "reason": f"dora_nav:{gate.get('reason') or 'estop'}",
                 "source": "dora_nav"}
            )
        self._dora_nav_estop = estop
        goal = view.part("goal")
        if goal is None:
            return
        goal_id, state = str(goal.get("id", "")), goal.get("state")
        with self._motion_lock:
            motion = self._motion
            if motion is None:
                return
            if _same_goal(goal_id, motion.goal_id):
                motion.seen = True
                if state in TERMINAL_STATES:
                    logger.info("goal %s ended: %s %s", goal_id, state, goal.get("reason", ""))
                    self._end_motion()
            elif motion.seen:
                logger.info("goal %s was replaced by %s", motion.goal_id, goal_id)
                self._end_motion()

    # ---- streams ----

    def state_snapshot(self) -> dict[str, Any]:
        """Return current state snapshot for 5 Hz state stream."""
        with self._seq_lock:
            self._state_seq += 1
            seq = self._state_seq
        snap: dict[str, Any] = {
            "robot_id": self.robot_id,
            "pose": None,
            "nav_status": None,
            "estopped": self.is_estopped,
            "estop_reason": self.estop_reason,
            "controller_holder": self._guard.holder,
            "seq": seq,
        }
        if self._bridge is None:
            return snap
        view = self._bridge.view()
        snap["dora_nav"] = view.summary()
        if not view.connected:
            return snap
        snap["pose"] = view.pose()[0]
        goal = view.part("goal")
        snap["nav_status"] = goal.get("state") if goal else None
        gate = view.part("gate") or {}
        if gate.get("estop") and not self.is_estopped:
            snap["estopped"] = True
            snap["estop_reason"] = f"dora_nav:{gate.get('reason') or 'estop'}"
        return snap

    def drain_safety_events(self) -> list[dict[str, Any]]:
        """Drain and return all queued safety events."""
        with self._seq_lock:
            out, self._safety_events = self._safety_events, []
        return out
