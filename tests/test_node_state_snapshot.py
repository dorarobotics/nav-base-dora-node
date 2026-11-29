from nav_base_node.node import NavBaseNode
from tests.fakes import FakeNavBridge, dora_nav_status


def _full_node():
    b = FakeNavBridge()
    n = NavBaseNode(robot_id="nav-base-test", nav_bridge=b)
    n.install_common_verbs()
    n.install_motion_verbs()
    n.install_localization_verbs()
    return n, b


def test_state_snapshot_has_required_fields():
    n, b = _full_node()
    b.set_status(dora_nav_status(goal=("g1", "ACTIVE")), age_s=0.1)
    snap = n.state_snapshot()
    assert snap["robot_id"] == "nav-base-test"
    assert snap["pose"] == {"x": 1.0, "y": 2.0, "theta": 0.5, "frame": "map", "age_s": 0.12}
    assert snap["nav_status"] == "ACTIVE"
    assert snap["estopped"] is False
    assert snap["controller_holder"] is None
    dn = snap["dora_nav"]
    assert dn["connected"] is True
    assert (dn["armed"], dn["estop"]) == (True, False)
    assert dn["goal"] == {"id": "g1", "state": "ACTIVE", "reason": ""}
    assert dn["localization"] == {"status": 0, "reason": "ok"}


def test_state_snapshot_before_dora_nav_answers():
    n, _ = _full_node()
    snap = n.state_snapshot()
    assert snap["pose"] is None
    assert snap["nav_status"] is None
    assert snap["dora_nav"] == {"connected": False, "error": "no status from Dora Nav yet"}


def test_state_snapshot_does_not_report_an_old_status_as_current():
    n, b = _full_node()
    b.set_status(dora_nav_status(goal=("g1", "ACTIVE")), age_s=3.0)
    snap = n.state_snapshot()
    assert snap["pose"] is None
    assert snap["nav_status"] is None
    assert snap["dora_nav"]["connected"] is False
    assert "3.0 s old" in snap["dora_nav"]["error"]


def test_state_snapshot_when_dora_nav_stops_answering():
    n, b = _full_node()
    b.set_status(dora_nav_status())
    b.set_unreachable("no reply from Dora Nav on 127.0.0.1:9999 within 1 s (status)")
    snap = n.state_snapshot()
    assert snap["pose"] is None
    assert snap["dora_nav"]["error"].startswith("no reply")


def test_state_snapshot_reflects_estop():
    n, _ = _full_node()
    n.dispatch("robot.estop", {"reason": "test"})
    snap = n.state_snapshot()
    assert snap["estopped"] is True
    assert snap["estop_reason"] == "test"


def test_state_snapshot_reflects_dora_nav_estop():
    n, b = _full_node()
    b.set_status(dora_nav_status(armed=False, estop=True))
    snap = n.state_snapshot()
    assert snap["estopped"] is True
    assert snap["estop_reason"] == "dora_nav:estop"
    assert n.is_estopped is False  # reported, not latched: released at the robot, it clears


def test_state_snapshot_has_monotonic_seq():
    n, _ = _full_node()
    assert n.state_snapshot()["seq"] == 1
    assert n.state_snapshot()["seq"] == 2


def test_state_snapshot_has_seq_without_bridge():
    n = NavBaseNode(robot_id="nav-base-test")
    n.install_common_verbs()
    assert n.state_snapshot()["seq"] == 1
