import math

from nav_base_node.nav_bridge import NavReply
from nav_base_node.node import NavBaseNode
from tests.fakes import FakeNavBridge, dora_nav_status

GET = "vendor.dora_nav.localization.get_pose"
SET = "vendor.dora_nav.localization.set_initial_pose"


def _node():
    b = FakeNavBridge()
    n = NavBaseNode(robot_id="nav-base-test", nav_bridge=b)
    n.install_common_verbs()
    n.install_localization_verbs()
    return n, b


def test_get_pose_returns_latest():
    n, b = _node()
    b.set_status(dora_nav_status(pose=(1.0, 2.0, 0.5)))
    out = n.dispatch(GET, {})
    assert out["ok"] is True
    assert out["data"]["pose"] == {"x": 1.0, "y": 2.0, "theta": 0.5, "frame": "map",
                                   "age_s": 0.02}


def test_get_pose_when_not_yet_received():
    n, _ = _node()
    out = n.dispatch(GET, {})
    assert out["ok"] is False
    assert out["code"] == "VENDOR_ERROR"
    assert "no pose" in out["msg"].lower()


def test_get_pose_when_localization_has_none():
    n, b = _node()
    b.set_status(dora_nav_status(pose=None, stale=("pose",)))
    out = n.dispatch(GET, {})
    assert out["ok"] is False
    assert "localization" in out["msg"]


def test_get_pose_refuses_a_stale_pose():
    n, b = _node()
    b.set_status(dora_nav_status(stale=("pose",)))
    out = n.dispatch(GET, {})
    assert out["ok"] is False
    assert "stale" in out["msg"]


def test_get_pose_when_dora_nav_is_gone():
    n, b = _node()
    b.set_status(dora_nav_status(), age_s=4.0)
    out = n.dispatch(GET, {})
    assert out["ok"] is False
    assert "4.0 s old" in out["msg"]


def test_set_initial_pose_sends_planar_pose():
    n, b = _node()
    pose = {"position": [-0.1, 0.2, 0.0],
            "orientation": [0.0, 0.0, math.sin(0.25), math.cos(0.25)]}
    out = n.dispatch(SET, {"pose": pose})
    assert out == {"ok": True, "code": "0"}
    (x, y, yaw), = b.initial_poses
    assert (x, y) == (-0.1, 0.2)
    assert math.isclose(yaw, 0.5)


def test_set_initial_pose_rejects_malformed_pose():
    n, b = _node()
    out = n.dispatch(SET, {"pose": {"position": [0, 0, 0]}})
    assert out["code"] == "INVALID_PARAMS"
    assert b.initial_poses == []


def test_set_initial_pose_refused():
    n, b = _node()
    b.reply = NavReply(ok=False, result="bad_request", reason="not a valid request")
    out = n.dispatch(SET, {"pose": {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]}})
    assert out["ok"] is False
    assert out["data"] == {"dora_nav_result": "bad_request"}
