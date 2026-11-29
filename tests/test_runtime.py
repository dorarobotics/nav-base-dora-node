"""Runtime/event-loop tests: a fake dora node, the real DoraNavBridge, and Dora Nav's
navigation interface v1 served over UDP by FakeDoraNav."""
import json
import math
import time

import pyarrow as pa
import pytest

from nav_base_node.dora_nav_api import NavApiClient
from nav_base_node.fake_dora_nav import FakeDoraNav
from nav_base_node.nav_bridge import DoraNavBridge
from nav_base_node.node import NavBaseNode
from nav_base_node.runtime import NavBaseRuntime
from tests.fakes import closed_udp_port

GO = "vendor.dora_nav.base.go_to_pose"
NORTH = {"position": [1.0, 2.0, 0.0],
         "orientation": [0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)]}


class FakeDoraNode:
    """Records send_output calls; decodes the pyarrow/JSON payloads."""

    def __init__(self) -> None:
        self.outputs: list[tuple[str, object]] = []

    def send_output(self, output_id: str, data) -> None:
        self.outputs.append((output_id, json.loads(data.to_pylist()[0])))

    def by_id(self, output_id: str) -> list:
        return [payload for (oid, payload) in self.outputs if oid == output_id]


@pytest.fixture
def dora_nav():
    with FakeDoraNav(auto_step=False) as fake:
        yield fake


def _runtime(addr: str, heartbeat_timeout_ms: int = 1000):
    bridge = DoraNavBridge(NavApiClient(addr, timeout_s=0.5))
    node = NavBaseNode(robot_id="nav-base-001", nav_bridge=bridge,
                       heartbeat_timeout_ms=heartbeat_timeout_ms)
    node.install_common_verbs()
    node.install_motion_verbs()
    node.install_localization_verbs()
    return NavBaseRuntime(node), node


def _cmd_request(verb: str, params: dict, request_id: str = "r1",
                 target: str = "nav-base-001") -> dict:
    env = {"verb": verb, "params": params, "request_id": request_id, "target": target}
    return {"type": "INPUT", "id": "cmd_request", "value": pa.array([json.dumps(env)])}


def _call(rt, verb: str, params: dict | None = None) -> dict:
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(verb, params or {}), fake)
    (resp,) = fake.by_id("cmd_response")
    return resp


def test_start_publishes_capabilities_advert_with_commands(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    fake = FakeDoraNode()
    rt.start(fake)
    rt.stop()
    caps = fake.by_id("capabilities")
    assert len(caps) == 1
    verbs = {cmd["verb"] for cmd in caps[0]["commands"]}
    assert "vendor.dora_nav.base.go_to_pose" in verbs


def test_go_to_pose_reaches_dora_nav(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    resp = _call(rt, GO, {"pose": NORTH, "control_source": "octos"})
    assert resp["ok"] is True
    goal_id = resp["data"]["goal_id"]
    assert dora_nav.goal["id"] == goal_id
    assert (dora_nav.goal["x"], dora_nav.goal["y"]) == (1.0, 2.0)
    assert math.isclose(dora_nav.goal["yaw"], math.pi / 2)


def test_goal_runs_to_the_end_in_the_state_stream(dora_nav):
    rt, node = _runtime(dora_nav.addr)
    _call(rt, GO, {"pose": NORTH, "control_source": "octos"})
    rt.poll_dora_nav_once()
    fake = FakeDoraNode()
    rt.publish_state_once(fake)
    state = fake.by_id("state")[0]
    assert state["nav_status"] == "ACTIVE"
    assert state["controller_holder"] == "octos"
    dora_nav.step(60.0)  # long enough to arrive
    rt.poll_dora_nav_once()
    rt.publish_state_once(fake)
    state = fake.by_id("state")[1]
    assert state["nav_status"] == "SUCCEEDED"
    assert state["pose"]["x"] == 1.0 and state["pose"]["y"] == 2.0
    assert math.isclose(state["pose"]["theta"], math.pi / 2)
    assert state["controller_holder"] is None  # the motion ended with the goal
    assert node._watchdog._armed is False


def test_go_to_pose_refused_while_dora_nav_is_disarmed(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    dora_nav.operator("disarm")
    resp = _call(rt, GO, {"pose": NORTH, "control_source": "octos"})
    assert resp["ok"] is False
    assert resp["code"] == "VENDOR_ERROR"
    assert resp["data"] == {"dora_nav_result": "not_armed"}


def test_set_initial_pose_then_get_pose(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    pose = {"position": [-0.5, 0.25, 0.0], "orientation": [0, 0, 0, 1]}
    assert _call(rt, "vendor.dora_nav.localization.set_initial_pose", {"pose": pose})["ok"]
    rt.poll_dora_nav_once()
    resp = _call(rt, "vendor.dora_nav.localization.get_pose")
    assert resp["ok"] is True
    p = resp["data"]["pose"]
    assert (p["x"], p["y"], p["theta"], p["frame"]) == (-0.5, 0.25, 0.0, "map")


def test_stop_cancels_the_goal_and_keeps_dora_nav_armed(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    _call(rt, GO, {"pose": NORTH, "control_source": "octos"})
    assert _call(rt, "vendor.dora_nav.base.stop")["ok"] is True
    assert (dora_nav.goal["state"], dora_nav.goal["reason"]) == ("CANCELED", "user")
    assert dora_nav.armed is True


def test_estop_estops_dora_nav(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    _call(rt, GO, {"pose": NORTH, "control_source": "octos"})
    assert _call(rt, "robot.estop", {"reason": "manual"})["ok"] is True
    assert (dora_nav.estop, dora_nav.armed) == (True, False)
    assert dora_nav.goal["state"] == "CANCELED"
    resp = _call(rt, GO, {"pose": NORTH, "control_source": "octos"})
    assert resp["ok"] is False and "estopped" in resp["msg"]


def test_estop_at_the_robot_shows_in_state_and_safety_events(dora_nav):
    rt, node = _runtime(dora_nav.addr)
    dora_nav.operator("estop")
    rt.poll_dora_nav_once()
    fake = FakeDoraNode()
    rt.tick_watchdog_once(fake)
    rt.publish_state_once(fake)
    (event,) = fake.by_id("safety_event")
    assert (event["kind"], event["source"]) == ("estop", "dora_nav")
    state = fake.by_id("state")[0]
    assert state["estopped"] is True and state["estop_reason"] == "dora_nav:estop"
    # released at the robot: the state clears (nav-base itself never latched)
    dora_nav.operator("release")
    rt.poll_dora_nav_once()
    rt.publish_state_once(fake)
    assert fake.by_id("state")[1]["estopped"] is False
    assert node.is_estopped is False


def test_watchdog_deadman_cancels_the_dora_nav_goal(dora_nav):
    rt, node = _runtime(dora_nav.addr, heartbeat_timeout_ms=20)
    _call(rt, GO, {"pose": NORTH, "control_source": "octos"})
    time.sleep(0.05)
    fake = FakeDoraNode()
    rt.tick_watchdog_once(fake)
    assert node.is_estopped is True
    assert (dora_nav.goal["state"], dora_nav.goal["reason"]) == ("CANCELED", "user")
    assert dora_nav.armed is True  # a controlled stop, not an e-stop
    assert any(e["kind"] == "heartbeat_timeout" for e in fake.by_id("safety_event"))


def test_dora_nav_not_running():
    rt, _ = _runtime(f"127.0.0.1:{closed_udp_port()}")
    t0 = time.monotonic()
    resp = _call(rt, GO, {"pose": NORTH, "control_source": "octos"})
    assert time.monotonic() - t0 < 0.4  # refused at once, no timeout wait
    assert resp["ok"] is False
    assert resp["data"] == {"dora_nav_result": "unreachable"}
    rt.poll_dora_nav_once()
    fake = FakeDoraNode()
    rt.publish_state_once(fake)
    dn = fake.by_id("state")[0]["dora_nav"]
    assert dn["connected"] is False
    assert "not reachable" in dn["error"]


def test_on_event_drops_foreign_target(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request("robot.heartbeat", {}, target="other"), fake)
    assert fake.by_id("cmd_response") == []


def test_on_event_ignores_other_inputs(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    fake = FakeDoraNode()
    ev = {"type": "INPUT", "id": "dora_nav_pose", "value": pa.array([json.dumps({"x": 1})])}
    assert rt.on_event(ev, fake) is True
    assert fake.outputs == []


def test_on_event_malformed_json_does_not_crash(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    fake = FakeDoraNode()
    ev = {"type": "INPUT", "id": "cmd_request", "value": pa.array(["{nope"])}
    assert rt.on_event(ev, fake) is True
    assert fake.by_id("cmd_response") == []


def test_on_event_stop_returns_false(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    assert rt.on_event({"type": "STOP"}, FakeDoraNode()) is False


def test_publish_state_once_emits_snapshot(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    fake = FakeDoraNode()
    rt.publish_state_once(fake)
    states = fake.by_id("state")
    assert len(states) == 1
    assert states[0]["robot_id"] == "nav-base-001"


def test_worker_threads_poll_dora_nav_and_stream_state(dora_nav):
    rt, _ = _runtime(dora_nav.addr)
    fake = FakeDoraNode()
    rt.start(fake)
    time.sleep(0.7)
    rt.stop()
    states = fake.by_id("state")
    assert len(states) >= 2
    assert states[-1]["dora_nav"]["connected"] is True
    assert any(r["cmd"] == "status" for r in dora_nav.requests)
