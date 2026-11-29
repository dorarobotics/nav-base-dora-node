import time

from nav_base_node.nav_bridge import NavReply
from nav_base_node.node import NavBaseNode
from tests.fakes import FakeNavBridge

GO = "vendor.dora_nav.base.go_to_pose"
POSE = {"position": [1.0, 0.0, 0.0], "orientation": [0, 0, 0, 1]}


def _node():
    n = NavBaseNode(robot_id="nav-base-test", nav_bridge=FakeNavBridge())
    n.install_common_verbs()
    return n


def test_estop_emits_safety_event():
    n = _node()
    n.dispatch("robot.estop", {"reason": "test"})
    events = n.drain_safety_events()
    assert len(events) == 1
    assert events[0]["kind"] == "estop"


def test_safety_events_have_monotonic_seq_starting_at_1():
    # seq must start at 1 so the bridge's events_since(seq > since) with the
    # default since=0 returns the first event (the get_recent_safety_events bug).
    n = _node()
    n.dispatch("robot.estop", {"reason": "a"})
    n._on_heartbeat_timeout(0.0)
    events = n.drain_safety_events()
    assert [e["seq"] for e in events] == [1, 2]


def test_drain_clears_queue():
    n = _node()
    n.dispatch("robot.estop", {"reason": "x"})
    _ = n.drain_safety_events()
    assert n.drain_safety_events() == []


def test_heartbeat_timeout_emits_safety_event():
    n = NavBaseNode(
        robot_id="nav-base-test", nav_bridge=FakeNavBridge(), heartbeat_timeout_ms=10
    )
    n.install_common_verbs()
    n._on_heartbeat_timeout(0.0)
    events = n.drain_safety_events()
    assert len(events) == 1
    assert events[0]["kind"] == "heartbeat_timeout"


def test_estop_estops_dora_nav():
    """estop must not just latch — Dora Nav is e-stopped too."""
    b = FakeNavBridge()
    n = NavBaseNode(robot_id="nav-base-test", nav_bridge=b)
    n.install_common_verbs()
    n.install_motion_verbs()
    n.dispatch(GO, {"pose": POSE, "control_source": "c"})
    out = n.dispatch("robot.estop", {"reason": "manual"})
    assert out == {"ok": True, "code": "0"}
    assert b.estops == 1
    assert n.is_estopped is True
    assert n._guard.holder is None  # the goal is over
    assert n._watchdog._armed is False


def test_estop_reports_when_dora_nav_does_not_confirm():
    b = FakeNavBridge()
    b.reply = NavReply.unreachable("no reply from Dora Nav")
    n = NavBaseNode(robot_id="nav-base-test", nav_bridge=b)
    n.install_common_verbs()
    out = n.dispatch("robot.estop", {"reason": "manual"})
    assert out["ok"] is False
    assert out["code"] == "VENDOR_ERROR"
    assert out["data"] == {"dora_nav_result": "unreachable"}
    # still latched, and still reported
    assert n.is_estopped is True
    assert [e["kind"] for e in n.drain_safety_events()] == ["estop"]


def test_watchdog_deadman_engages_estop_and_cancels_the_goal():
    b = FakeNavBridge()
    n = NavBaseNode(robot_id="nav-base-test", nav_bridge=b, heartbeat_timeout_ms=20)
    n.install_common_verbs()
    n.install_motion_verbs()
    # Commanding motion arms the watchdog.
    n.dispatch(GO, {"pose": POSE, "control_source": "c"})
    time.sleep(0.05)
    n._watchdog.tick()
    assert n.is_estopped is True
    assert n.estop_reason == "heartbeat_timeout"
    # a controlled stop in Dora Nav (cancel), not an e-stop
    assert (b.cancels, b.estops) == (1, 0)
    assert n._guard.holder is None
    assert any(e["kind"] == "heartbeat_timeout" for e in n.drain_safety_events())


def test_heartbeats_keep_the_goal_going():
    b = FakeNavBridge()
    n = NavBaseNode(robot_id="nav-base-test", nav_bridge=b, heartbeat_timeout_ms=60)
    n.install_common_verbs()
    n.install_motion_verbs()
    n.dispatch(GO, {"pose": POSE, "control_source": "c"})
    for _ in range(4):
        time.sleep(0.03)
        n.dispatch("robot.heartbeat", {})
        n._watchdog.tick()
    assert n.is_estopped is False
    assert b.cancels == 0
