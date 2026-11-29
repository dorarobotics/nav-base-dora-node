import math

from nav_base_node.nav_bridge import NavReply
from nav_base_node.node import NavBaseNode
from tests.fakes import FakeNavBridge

GO = "vendor.dora_nav.base.go_to_pose"
NORTH = {"position": [1.0, 2.0, 0.0],
         "orientation": [0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)]}


def _node(**kw):
    b = FakeNavBridge()
    n = NavBaseNode(robot_id="nav-base-test", nav_bridge=b, **kw)
    n.install_common_verbs()
    n.install_motion_verbs()
    return n, b


def test_go_to_pose_sends_goal_with_yaw_from_quaternion():
    n, b = _node()
    out = n.dispatch(GO, {"pose": NORTH, "control_source": "test"})
    assert out["ok"] is True
    assert out["data"] == {"goal_id": "g1"}
    (x, y, yaw), = b.goals
    assert (x, y) == (1.0, 2.0)
    assert math.isclose(yaw, math.pi / 2)


def test_go_to_pose_accepts_unnormalized_quaternion():
    n, b = _node()
    n.dispatch(GO, {"pose": {"position": [0, 0, 0], "orientation": [0, 0, 2, 0]}})
    assert math.isclose(abs(b.goals[0][2]), math.pi)


def test_go_to_pose_rejects_malformed_pose():
    n, b = _node()
    for pose in (
        {"position": [1.0]},
        {"position": [1.0, 2.0, 0.0], "orientation": [0, 0, 0]},
        {"position": [1.0, 2.0, 0.0], "orientation": [0, 0, 0, 0]},
        {"position": [float("nan"), 2.0, 0.0], "orientation": [0, 0, 0, 1]},
        {"position": ["1", 2.0, 0.0], "orientation": [0, 0, 0, 1]},
        "kitchen",
    ):
        out = n.dispatch(GO, {"pose": pose, "control_source": "test"})
        assert out["ok"] is False, pose
        assert out["code"] == "INVALID_PARAMS", pose
    assert b.goals == []


def test_go_to_pose_blocked_by_estop():
    n, b = _node()
    n.dispatch("robot.estop", {"reason": "test"})
    out = n.dispatch(GO, {"pose": NORTH, "control_source": "test"})
    assert out["ok"] is False
    assert out["code"] == "VENDOR_ERROR"
    assert b.goals == []


def test_go_to_pose_acquires_motion_lock():
    n, b = _node()
    n._guard.acquire("other")
    out = n.dispatch(GO, {"pose": NORTH, "control_source": "me"})
    assert out["ok"] is False
    assert out["code"] == "CONTROLLER_BUSY"
    assert b.goals == []


def test_go_to_pose_holds_the_slot_and_arms_the_deadman():
    n, _ = _node()
    n.dispatch(GO, {"pose": NORTH, "control_source": "me"})
    assert n._guard.holder == "me"
    assert n._watchdog._armed is True


def test_go_to_pose_refused_by_dora_nav():
    n, b = _node()
    b.goal_reply = NavReply(ok=False, result="not_armed", reason="the gate is not armed")
    out = n.dispatch(GO, {"pose": NORTH, "control_source": "me"})
    assert out["ok"] is False
    assert out["code"] == "VENDOR_ERROR"
    assert out["data"] == {"dora_nav_result": "not_armed"}
    assert "not_armed" in out["msg"]
    # a refused goal is no motion: the slot is free again and the deadman stays off
    assert n._guard.holder is None
    assert n._watchdog._armed is False


def test_go_to_pose_refused_keeps_a_slot_held_before():
    n, b = _node()
    n.dispatch(GO, {"pose": NORTH, "control_source": "me"})
    b.goal_reply = NavReply(ok=False, result="estop_active")
    n.dispatch(GO, {"pose": NORTH, "control_source": "me"})
    assert n._guard.holder == "me"


def test_go_to_pose_when_dora_nav_unreachable():
    n, b = _node()
    b.goal_reply = NavReply.unreachable("no reply from Dora Nav on 127.0.0.1:9999")
    out = n.dispatch(GO, {"pose": NORTH, "control_source": "me"})
    assert out["ok"] is False
    assert out["code"] == "VENDOR_ERROR"
    assert out["data"] == {"dora_nav_result": "unreachable"}


def _named_node(tmp_path, text):
    yml = tmp_path / "wp.yaml"
    yml.write_text(text)
    b = FakeNavBridge()
    n = NavBaseNode(robot_id="nav-base-test", nav_bridge=b, waypoints_path=str(yml))
    n.install_common_verbs()
    n.install_motion_verbs()
    return n, b


def test_go_to_named_sends_resolved_pose(tmp_path):
    n, b = _named_node(
        tmp_path, "charger:\n  position: [-2.0, 0.5, 0.0]\n  orientation: [0.0, 0.0, 1.0, 0.0]\n"
    )
    out = n.dispatch("vendor.dora_nav.base.go_to_named", {"name": "charger",
                                                         "control_source": "test"})
    assert out["ok"] is True
    (x, y, yaw), = b.goals
    assert (x, y) == (-2.0, 0.5)
    assert math.isclose(abs(yaw), math.pi)


def test_go_to_named_rejects_unknown_name(tmp_path):
    n, b = _named_node(tmp_path, "home:\n  position: [0,0,0]\n  orientation: [0,0,0,1]\n")
    out = n.dispatch("vendor.dora_nav.base.go_to_named", {"name": "attic",
                                                         "control_source": "test"})
    assert out["ok"] is False
    assert out["code"] == "INVALID_PARAMS"
    assert b.goals == []


def test_go_to_named_rejects_malformed_waypoint(tmp_path):
    n, b = _named_node(tmp_path, "home:\n  position: [0,0,0]\n")
    out = n.dispatch("vendor.dora_nav.base.go_to_named", {"name": "home"})
    assert out["code"] == "INVALID_PARAMS"
    assert "home" in out["msg"]
    assert b.goals == []


def test_stop_cancels_the_goal():
    n, b = _node()
    n.dispatch(GO, {"pose": NORTH, "control_source": "test"})
    out = n.dispatch("vendor.dora_nav.base.stop", {})
    assert out["ok"] is True
    assert b.cancels == 1
    assert b.estops == 0


def test_stop_still_works_during_estop():
    """stop should work even if estopped — it's used to bring the robot to rest."""
    n, b = _node()
    n.dispatch("robot.estop", {"reason": "test"})
    out = n.dispatch("vendor.dora_nav.base.stop", {})
    assert out["ok"] is True
    assert b.cancels == 1


def test_stop_reports_when_dora_nav_does_not_answer():
    n, b = _node()
    b.reply = NavReply.unreachable("no reply")
    out = n.dispatch("vendor.dora_nav.base.stop", {})
    assert out["ok"] is False
    assert out["code"] == "VENDOR_ERROR"


def test_no_set_velocity_verb():
    """Dora Nav's navigation interface takes no velocity commands."""
    n, _ = _node()
    out = n.dispatch("vendor.dora_nav.base.set_velocity", {"linear": 0.3, "angular": 0.0})
    assert out["code"] == "INVALID_PARAMS"
    assert "unknown verb" in out["msg"]


def test_go_to_named_takes_flat_waypoints(tmp_path):
    n, b = _named_node(tmp_path, "kitchen: { x: 2.0, y: 1.0, theta: 1.5 }\ndock: { x: 0, y: 0 }\n")
    assert n.dispatch("vendor.dora_nav.base.go_to_named", {"name": "kitchen"})["ok"] is True
    assert n.dispatch("vendor.dora_nav.base.go_to_named", {"name": "dock"})["ok"] is True
    assert b.goals == [(2.0, 1.0, 1.5), (0.0, 0.0, 0.0)]


def test_go_to_named_rejects_a_bad_flat_waypoint(tmp_path):
    n, b = _named_node(tmp_path, "attic: { x: up, y: 1.0 }\n")
    out = n.dispatch("vendor.dora_nav.base.go_to_named", {"name": "attic"})
    assert out["code"] == "INVALID_PARAMS"
    assert b.goals == []
